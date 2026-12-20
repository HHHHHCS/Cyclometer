#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/sdspi_host.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "sdkconfig.h"

#include "sdcard.h"
#include "sdcard/sdcard_cfg.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("sdcard")
#endif

/* TF card wiring is SPI: card DO -> host MISO (IO40), card DI <- host MOSI
 * (IO41), CLK (IO39), CS (IO38). The ESP32-S3 has two general-purpose SPI
 * hosts; this driver claims SPI2_HOST. Board allocation: GY-91 moved to I2C
 * (SDA=IO6/SCL=IO5) and ST7789 owns SPI3, so SPI2 belongs to the TF card. If
 * another driver ever owns SPI2 first, spi_bus_initialize() reports
 * ESP_ERR_INVALID_STATE and sdcardInit() fails without touching that bus. */
#ifndef SDCARD_SPI_HOST
#define SDCARD_SPI_HOST SPI2_HOST
#endif

/* Escape hatch for the Octal-PSRAM pad guard. Default 0 keeps the protection
 * on. Only set this to 1 after confirming the module really does not bond the
 * SD pins to the in-package PSRAM (for example a Quad-PSRAM part). */
#ifndef SDCARD_ALLOW_PSRAM_PIN_CONFLICT
#define SDCARD_ALLOW_PSRAM_PIN_CONFLICT (0)
#endif

/* In-package Octal PSRAM on ESP32-S3-WROOM-1 N8R8/N16R8 modules is bonded to
 * IO35/IO36/IO37 (ESP32-S3-WROOM-1 datasheet v1.8, Table 3-1 note b, p.12).
 * Treat the wider IO33-IO37 window as reserved so new pin plans stay clear. */
#define SDCARD_PSRAM_WINDOW_FIRST_PIN (33)
#define SDCARD_PSRAM_WINDOW_LAST_PIN (37)

/* Built from sdkconfig, so the guard follows the actual PSRAM mode instead of
 * a hand-maintained copy. */
#if defined(CONFIG_SPIRAM) && defined(CONFIG_SPIRAM_MODE_OCT)
#define SDCARD_OCTAL_PSRAM_ENABLED (1)
#else
#define SDCARD_OCTAL_PSRAM_ENABLED (0)
#endif

enum
{
    SDCARD_HOST_MAX_FREQ_KHZ = SDMMC_FREQ_DEFAULT,
    /* Same headroom as the official IDF sdspi example: a 512-byte block plus
     * the command/response/CRC framing fits comfortably in a DMA descriptor. */
    SDCARD_SPI_MAX_TRANSFER_BYTES = 4000,
    SDCARD_MAX_FILES = 5,
    SDCARD_ALLOC_UNIT_BYTES = 16 * 1024,
    SDCARD_MOUNT_ATTEMPTS = 3,
    SDCARD_MOUNT_RETRY_DELAY_MS = 250,
    /* Hot-plug polling: quiet retries back off from 0.5 s to 2 s. Removal is
     * confirmed over three consecutive polls before the volume is unmounted. */
    SDCARD_HOTPLUG_RETRY_MIN_MS = 500,
    SDCARD_HOTPLUG_RETRY_MAX_MS = 2000,
    SDCARD_HOTPLUG_REMOVE_CONFIRM_POLLS = 3,
};

struct SdCardState
{
    uint8_t mounted;
    uint8_t bus_initialized;
    uint8_t status_fail_count;
    uint32_t retry_delay_ms;
    int64_t next_retry_us;
    sdmmc_card_t *card;
};

static struct SdCardState g_sdcard_state = {
    .mounted = 0,
    .bus_initialized = 0,
    .status_fail_count = 0,
    .retry_delay_ms = SDCARD_HOTPLUG_RETRY_MIN_MS,
    .next_retry_us = 0,
    .card = NULL,
};

/* One DMA-friendly sector used only for the read-only removal health check.
 * Reading sector 0 does not modify the card or its filesystem. */
static uint8_t s_health_sector[512] __attribute__((aligned(4)));

/* SDSPI/FATFS log ERROR on every probe while a card is absent. Quiet retry
 * polls temporarily silence only their tags, then restore the prior levels. */
static const char *const kQuietLogTags[] = {
    "vfs_fat_sdmmc",
    "sdmmc_init",
    "sdmmc_cmd",
    "sdmmc_common",
    "sdmmc_sd",
    "sdspi_host",
    "sdspi_transaction",
};
static esp_log_level_t s_saved_log_levels[sizeof(kQuietLogTags) / sizeof(kQuietLogTags[0])];

static void sdcardQuietLogsBegin(void)
{
    for (size_t i = 0; i < sizeof(kQuietLogTags) / sizeof(kQuietLogTags[0]); ++i)
    {
        s_saved_log_levels[i] = esp_log_level_get(kQuietLogTags[i]);
        esp_log_level_set(kQuietLogTags[i], ESP_LOG_NONE);
    }
}

static void sdcardQuietLogsEnd(void)
{
    for (size_t i = 0; i < sizeof(kQuietLogTags) / sizeof(kQuietLogTags[0]); ++i)
    {
        esp_log_level_set(kQuietLogTags[i], s_saved_log_levels[i]);
    }
}

struct SdCardSignal
{
    const char *name;
    int pin;
};

/* Compile-time/run-time guard: refuse to hand IO33-IO37 to the card while the
 * in-package Octal PSRAM is enabled, because those pads are bonded inside the
 * module and stealing them corrupts the running PSRAM. */
static int sdcardCheckWiringSafety(const SDCardAttribute_t *attr)
{
    const struct SdCardSignal signals[] = {
        { "CLK", attr->clk_pin },
        { "MOSI/DI", attr->mosi_pin },
        { "MISO/DO", attr->miso_pin },
        { "CS", attr->cs_pin },
    };
    const size_t signal_num = sizeof(signals) / sizeof(signals[0]);
    size_t i;
    int conflict = 0;
    int last_pin = -1;
    const char *last_signal = NULL;

    for (i = 0; i < signal_num; ++i)
    {
        if (signals[i].pin < SDCARD_PSRAM_WINDOW_FIRST_PIN ||
            signals[i].pin > SDCARD_PSRAM_WINDOW_LAST_PIN)
        {
            continue;
        }

        conflict = 1;
        last_pin = signals[i].pin;
        last_signal = signals[i].name;
        PLATFORM_LOGW(LOG_TAG,
                      "TF SPI %s uses IO%d, inside the IO%d-IO%d in-package PSRAM pad window.",
                      signals[i].name,
                      signals[i].pin,
                      SDCARD_PSRAM_WINDOW_FIRST_PIN,
                      SDCARD_PSRAM_WINDOW_LAST_PIN);
    }

    if (!conflict)
    {
        return SDCARD_OK;
    }

    if (!SDCARD_OCTAL_PSRAM_ENABLED)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "Octal PSRAM is disabled in this build; IO%d remains a normal GPIO, "
                      "so the TF SPI wiring is allowed to continue.",
                      last_pin);
        return SDCARD_OK;
    }

    if (SDCARD_ALLOW_PSRAM_PIN_CONFLICT)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "SDCARD_ALLOW_PSRAM_PIN_CONFLICT=1 overrides the Octal-PSRAM pad guard; "
                      "TF SPI %s on IO%d will be driven by the SPI host and may corrupt PSRAM.",
                      last_signal,
                      last_pin);
        return SDCARD_OK;
    }

    PLATFORM_LOGE(LOG_TAG,
                  "Refusing to init TF SPI: %s on IO%d conflicts with the in-package Octal "
                  "PSRAM (ESP32-S3-WROOM-1 datasheet v1.8, Table 3-1 note b, p.12: IO35/IO36/IO37 "
                  "are bonded to the Octal SPIRAM and are not available for other uses).",
                  last_signal,
                  last_pin);
    PLATFORM_LOGE(LOG_TAG,
                  "Remedies: (1) move the TF SPI lines to free pins outside IO33-IO37 and "
                  "update components/bsp/devices/sdcard/sdcard_cfg.c; (2) use a Quad-PSRAM "
                  "module; (3) set SDCARD_ALLOW_PSRAM_PIN_CONFLICT=1 only after verifying the "
                  "pads are truly free.");
    return SDCARD_ERR_PSRAM_PIN_CONFLICT;
}

static void sdcardReleaseSpiBus(const bool verbose)
{
    esp_err_t err;

    if (!g_sdcard_state.bus_initialized)
    {
        return;
    }

    err = spi_bus_free(SDCARD_SPI_HOST);
    if (err != ESP_OK)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "Failed to release TF card SPI%d bus, err=0x%x.",
                      (int)SDCARD_SPI_HOST + 1,
                      (unsigned int)err);
        return;
    }

    g_sdcard_state.bus_initialized = 0;
    if (verbose)
    {
        PLATFORM_LOGI(LOG_TAG, "TF card SPI%d bus released.", (int)SDCARD_SPI_HOST + 1);
    }
    else
    {
        PLATFORM_LOGD(LOG_TAG, "TF card SPI%d bus released.", (int)SDCARD_SPI_HOST + 1);
    }
}

static int sdcardMountCard(const bool verbose)
{
    const SDCardAttribute_t *attr;
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = SDCARD_MAX_FILES,
        .allocation_unit_size = SDCARD_ALLOC_UNIT_BYTES,
    };
    int safety;
    int attempt;
    esp_err_t err = ESP_FAIL;

    if (g_sdcard_state.mounted)
    {
        return SDCARD_OK;
    }

    attr = get_sdcard_attr_by_id(SDCARD_ATTR_ID_DEFAULT);
    if (attr == NULL)
    {
        PLATFORM_LOGE(LOG_TAG, "TF card wiring config is missing.");
        return SDCARD_ERR_CONFIG_MISSING;
    }

    safety = sdcardCheckWiringSafety(attr);
    if (safety != SDCARD_OK)
    {
        return safety;
    }

    if (!g_sdcard_state.bus_initialized)
    {
        const spi_bus_config_t bus_config = {
            .mosi_io_num = attr->mosi_pin,
            .miso_io_num = attr->miso_pin,
            .sclk_io_num = attr->clk_pin,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
            .max_transfer_sz = SDCARD_SPI_MAX_TRANSFER_BYTES,
        };

        err = spi_bus_initialize(SDCARD_SPI_HOST, &bus_config, SDSPI_DEFAULT_DMA);
        if (err != ESP_OK)
        {
            PLATFORM_LOGE(LOG_TAG,
                          "TF card SPI%d bus init failed, err=0x%x (%s); the host may already "
                          "be owned by another SPI driver.",
                          (int)SDCARD_SPI_HOST + 1,
                          (unsigned int)err,
                          esp_err_to_name(err));
            return SDCARD_ERR_SPI_BUS_INIT;
        }

        g_sdcard_state.bus_initialized = 1;
        if (verbose)
        {
            PLATFORM_LOGI(LOG_TAG,
                          "TF card SPI%d bus initialized: CLK=IO%d MOSI/DI=IO%d MISO/DO=IO%d.",
                          (int)SDCARD_SPI_HOST + 1,
                          attr->clk_pin,
                          attr->mosi_pin,
                          attr->miso_pin);
        }
        else
        {
            PLATFORM_LOGD(LOG_TAG,
                          "TF card SPI%d bus initialized for quiet hot-plug probe.",
                          (int)SDCARD_SPI_HOST + 1);
        }
    }

    host.slot = SDCARD_SPI_HOST;
    host.max_freq_khz = SDCARD_HOST_MAX_FREQ_KHZ;

    /* One data line only: card DI is the host output, card DO the host input.
     * CS is driven by the sdspi driver as a GPIO, not by a second SPI device. */
    slot_config.host_id = SDCARD_SPI_HOST;
    slot_config.gpio_cs = (gpio_num_t)attr->cs_pin;
    slot_config.gpio_cd = SDSPI_SLOT_NO_CD;
    slot_config.gpio_wp = SDSPI_SLOT_NO_WP;
    slot_config.gpio_int = SDSPI_SLOT_NO_INT;

    for (attempt = 1; attempt <= SDCARD_MOUNT_ATTEMPTS; ++attempt)
    {
        g_sdcard_state.card = NULL;
        err = esp_vfs_fat_sdspi_mount(SDCARD_MOUNT_POINT,
                                      &host,
                                      &slot_config,
                                      &mount_config,
                                      &g_sdcard_state.card);
        if (err == ESP_OK)
        {
            const uint64_t capacity_bytes =
                (uint64_t)(uint32_t)g_sdcard_state.card->csd.capacity
                * (uint64_t)(uint32_t)g_sdcard_state.card->csd.sector_size;

            g_sdcard_state.mounted = 1;
            PLATFORM_LOGI(LOG_TAG,
                          "TF card mounted at %s over SPI%d (CLK=IO%d DI/MOSI=IO%d DO/MISO=IO%d "
                          "CS=IO%d, max=%d kHz).",
                          SDCARD_MOUNT_POINT,
                          (int)SDCARD_SPI_HOST + 1,
                          attr->clk_pin,
                          attr->mosi_pin,
                          attr->miso_pin,
                          attr->cs_pin,
                          SDCARD_HOST_MAX_FREQ_KHZ);
            PLATFORM_LOGI(LOG_TAG,
                          "TF card info: name=%.8s type=%s capacity=%u sectors x %u B "
                          "(%u MiB) real_freq=%d kHz.",
                          g_sdcard_state.card->cid.name,
                          g_sdcard_state.card->is_mmc ? "MMC" : "SD",
                          (unsigned int)g_sdcard_state.card->csd.capacity,
                          (unsigned int)g_sdcard_state.card->csd.sector_size,
                          (unsigned int)(capacity_bytes / (1024u * 1024u)),
                          g_sdcard_state.card->real_freq_khz);
            return SDCARD_OK;
        }

        g_sdcard_state.card = NULL;
        if (verbose)
        {
            PLATFORM_LOGW(LOG_TAG,
                          "TF card SPI mount attempt %d/%d failed, err=0x%x (%s).",
                          attempt,
                          SDCARD_MOUNT_ATTEMPTS,
                          (unsigned int)err,
                          esp_err_to_name(err));
        }
        else
        {
            PLATFORM_LOGD(LOG_TAG,
                          "Quiet hot-plug probe attempt %d/%d failed, err=0x%x (%s).",
                          attempt,
                          SDCARD_MOUNT_ATTEMPTS,
                          (unsigned int)err,
                          esp_err_to_name(err));
        }

        if (attempt < SDCARD_MOUNT_ATTEMPTS)
        {
            vTaskDelay(pdMS_TO_TICKS(SDCARD_MOUNT_RETRY_DELAY_MS));
        }
    }

    sdcardReleaseSpiBus(verbose);
    if (verbose)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "TF card not mounted at %s after %d SPI attempts, err=0x%x (%s): no card "
                      "inserted, card not in SPI mode, or wiring/bus problem.",
                      SDCARD_MOUNT_POINT,
                      SDCARD_MOUNT_ATTEMPTS,
                      (unsigned int)err,
                      esp_err_to_name(err));
    }
    return SDCARD_ERR_MOUNT_FAILED;
}

int sdcardInit(void)
{
    const int ret = sdcardMountCard(true);

    g_sdcard_state.status_fail_count = 0;
    g_sdcard_state.retry_delay_ms = SDCARD_HOTPLUG_RETRY_MIN_MS;
    g_sdcard_state.next_retry_us =
        ret == SDCARD_OK
            ? 0
            : platformTimeNowUs() + (int64_t)SDCARD_HOTPLUG_RETRY_MIN_MS * 1000;
    return ret;
}

int sdcardHotplugPoll(void)
{
    const int64_t now_us = platformTimeNowUs();

    if (g_sdcard_state.mounted)
    {
        if (g_sdcard_state.card == NULL)
        {
            g_sdcard_state.mounted = 0;
            return 0;
        }

        /* Read sector 0 directly: strictly read-only, independent of FATFS
         * caches. CMD13 alone is not enough because a removed card can leave
         * MISO low, which the SPI layer would accept as a valid R1=0x00.
         * A block read still requires a valid data token/CRC and times out
         * when the card is gone. Require consecutive failures so one noisy
         * transaction cannot unmount the card. */
        sdcardQuietLogsBegin();
        const esp_err_t status =
            sdmmc_read_sectors(g_sdcard_state.card, s_health_sector, 0, 1);
        sdcardQuietLogsEnd();
        if (status == ESP_OK)
        {
            g_sdcard_state.status_fail_count = 0;
            return 1;
        }

        if (g_sdcard_state.status_fail_count < UINT8_MAX)
        {
            ++g_sdcard_state.status_fail_count;
        }
        PLATFORM_LOGD(LOG_TAG,
                      "TF card presence read failed (%u/%d), err=0x%x (%s).",
                      (unsigned)g_sdcard_state.status_fail_count,
                      SDCARD_HOTPLUG_REMOVE_CONFIRM_POLLS,
                      (unsigned int)status,
                      esp_err_to_name(status));
        if (g_sdcard_state.status_fail_count < SDCARD_HOTPLUG_REMOVE_CONFIRM_POLLS)
        {
            return 1;
        }

        PLATFORM_LOGW(LOG_TAG,
                      "TF card removed or no longer responding (read err=0x%x); unmounting.",
                      (unsigned int)status);
        sdcardDeinit();
        g_sdcard_state.retry_delay_ms = SDCARD_HOTPLUG_RETRY_MIN_MS;
        g_sdcard_state.next_retry_us =
            now_us + (int64_t)SDCARD_HOTPLUG_RETRY_MIN_MS * 1000;
        return 0;
    }

    if (now_us < g_sdcard_state.next_retry_us)
    {
        return 0;
    }

    sdcardQuietLogsBegin();
    const int ret = sdcardMountCard(false);
    sdcardQuietLogsEnd();
    if (ret == SDCARD_OK)
    {
        g_sdcard_state.status_fail_count = 0;
        g_sdcard_state.retry_delay_ms = SDCARD_HOTPLUG_RETRY_MIN_MS;
        g_sdcard_state.next_retry_us = 0;
        PLATFORM_LOGI(LOG_TAG,
                      "TF card hot-plug: inserted card mounted at %s.",
                      SDCARD_MOUNT_POINT);
        return 1;
    }

    g_sdcard_state.next_retry_us =
        platformTimeNowUs() + (int64_t)g_sdcard_state.retry_delay_ms * 1000;
    if (g_sdcard_state.retry_delay_ms < SDCARD_HOTPLUG_RETRY_MAX_MS)
    {
        g_sdcard_state.retry_delay_ms *= 2;
        if (g_sdcard_state.retry_delay_ms > SDCARD_HOTPLUG_RETRY_MAX_MS)
        {
            g_sdcard_state.retry_delay_ms = SDCARD_HOTPLUG_RETRY_MAX_MS;
        }
    }
    return 0;
}

void sdcardDeinit(void)
{
    if (!g_sdcard_state.mounted)
    {
        sdcardReleaseSpiBus(true);
        return;
    }

    /* Removing the sdspi device detaches its SPI device handle and CS GPIO;
     * the bus itself stays allocated until sdcardReleaseSpiBus(). */
    if (esp_vfs_fat_sdcard_unmount(SDCARD_MOUNT_POINT, g_sdcard_state.card) != ESP_OK)
    {
        PLATFORM_LOGW(LOG_TAG, "TF card unmount reported an error.");
    }

    g_sdcard_state.card = NULL;
    g_sdcard_state.mounted = 0;
    g_sdcard_state.status_fail_count = 0;
    sdcardReleaseSpiBus(true);
    PLATFORM_LOGI(LOG_TAG, "TF card unmounted from %s.", SDCARD_MOUNT_POINT);
}

int sdcardIsMounted(void)
{
    return g_sdcard_state.mounted ? 1 : 0;
}

int sdcardGetMountPoint(const char **mount_point)
{
    if (mount_point == NULL)
    {
        return SDCARD_ERR_INVALID_ARG;
    }

    if (!g_sdcard_state.mounted)
    {
        return SDCARD_ERR_NOT_MOUNTED;
    }

    *mount_point = SDCARD_MOUNT_POINT;
    return SDCARD_OK;
}
