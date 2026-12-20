#include <stddef.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_err.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "sdkconfig.h"

#include "sdcard.h"
#include "sdcard/sdcard_cfg.h"

#include "platform_abstraction/platform_log.h"

#ifndef LOG_TAG
#define LOG_TAG ("sdcard")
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
    SDCARD_BUS_WIDTH = 4,
    SDCARD_HOST_MAX_FREQ_KHZ = SDMMC_FREQ_DEFAULT,
    SDCARD_MAX_FILES = 5,
    SDCARD_ALLOC_UNIT_BYTES = 16 * 1024,
    SDCARD_MOUNT_ATTEMPTS = 3,
    SDCARD_MOUNT_RETRY_DELAY_MS = 250,
};

struct SdCardState
{
    uint8_t mounted;
    sdmmc_card_t *card;
};

static struct SdCardState g_sdcard_state = {
    .mounted = 0,
    .card = NULL,
};

struct SdCardSignal
{
    const char *name;
    int pin;
};

/* Compile-time/run-time guard: refuse to hand IO33-IO37 to SDMMC while the
 * in-package Octal PSRAM is enabled, because those pads are bonded inside the
 * module and stealing them corrupts the running PSRAM. */
static int sdcardCheckWiringSafety(const SDCardAttribute_t *attr)
{
    const struct SdCardSignal signals[] = {
        { "CLK", attr->clk_pin },
        { "CMD", attr->cmd_pin },
        { "DAT0", attr->dat0_pin },
        { "DAT1", attr->dat1_pin },
        { "DAT2", attr->dat2_pin },
        { "DAT3", attr->dat3_pin },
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
                      "SD %s uses IO%d, inside the IO%d-IO%d in-package PSRAM pad window.",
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
                      "so the SD wiring is allowed to continue.",
                      last_pin);
        return SDCARD_OK;
    }

    if (SDCARD_ALLOW_PSRAM_PIN_CONFLICT)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "SDCARD_ALLOW_PSRAM_PIN_CONFLICT=1 overrides the Octal-PSRAM pad guard; "
                      "SD %s on IO%d will be driven by SDMMC and may corrupt in-package PSRAM.",
                      last_signal,
                      last_pin);
        return SDCARD_OK;
    }

    PLATFORM_LOGE(LOG_TAG,
                  "Refusing to init SDMMC: SD %s on IO%d conflicts with the in-package Octal "
                  "PSRAM (ESP32-S3-WROOM-1 datasheet v1.8, Table 3-1 note b, p.12: IO35/IO36/IO37 "
                  "are bonded to the Octal SPIRAM and are not available for other uses).",
                  last_signal,
                  last_pin);
    PLATFORM_LOGE(LOG_TAG,
                  "Remedies: (1) rewire CLK/CMD/DAT0-DAT3 to free pins outside IO33-IO37 and "
                  "update components/bsp/devices/sdcard/sdcard_cfg.c; (2) use a Quad-PSRAM "
                  "module; (3) set SDCARD_ALLOW_PSRAM_PIN_CONFLICT=1 only after verifying the "
                  "pads are truly free.");
    PLATFORM_LOGE(LOG_TAG,
                  "Note on free pins: IO26-IO32 are the in-package flash/PSRAM SPI0/1 pads "
                  "(chip datasheet v2.2, Table 2-14, p.31) and IO0/IO3/IO45/IO46 are strapping "
                  "pins (chip datasheet v2.2, Section 2.3.5, p.26), so they are not free "
                  "alternates either.");
    return SDCARD_ERR_PSRAM_PIN_CONFLICT;
}

int sdcardInit(void)
{
    const SDCardAttribute_t *attr;
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    esp_vfs_fat_mount_config_t mount_config = {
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
        PLATFORM_LOGE(LOG_TAG, "SD card wiring config is missing.");
        return SDCARD_ERR_CONFIG_MISSING;
    }

    safety = sdcardCheckWiringSafety(attr);
    if (safety != SDCARD_OK)
    {
        return safety;
    }

    host.slot = SDMMC_HOST_SLOT_1;
    host.max_freq_khz = SDCARD_HOST_MAX_FREQ_KHZ;

    /* Pins come from sdcard_cfg; d4-d7 stay unused because this is a 4-bit
     * slot, so force them to NC instead of the SoC default pins. */
    slot_config.clk = (gpio_num_t)attr->clk_pin;
    slot_config.cmd = (gpio_num_t)attr->cmd_pin;
    slot_config.d0 = (gpio_num_t)attr->dat0_pin;
    slot_config.d1 = (gpio_num_t)attr->dat1_pin;
    slot_config.d2 = (gpio_num_t)attr->dat2_pin;
    slot_config.d3 = (gpio_num_t)attr->dat3_pin;
    slot_config.d4 = GPIO_NUM_NC;
    slot_config.d5 = GPIO_NUM_NC;
    slot_config.d6 = GPIO_NUM_NC;
    slot_config.d7 = GPIO_NUM_NC;
    /* No card-detect / write-protect pins are known on this board. */
    slot_config.cd = SDMMC_SLOT_NO_CD;
    slot_config.wp = SDMMC_SLOT_NO_WP;
    slot_config.width = SDCARD_BUS_WIDTH;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    for (attempt = 1; attempt <= SDCARD_MOUNT_ATTEMPTS; ++attempt)
    {
        err = esp_vfs_fat_sdmmc_mount(SDCARD_MOUNT_POINT,
                                      &host,
                                      &slot_config,
                                      &mount_config,
                                      &g_sdcard_state.card);
        if (err == ESP_OK)
        {
            g_sdcard_state.mounted = 1;
            PLATFORM_LOGI(LOG_TAG,
                          "SD card mounted at %s (clk=IO%d cmd=IO%d dat0..3=IO%d/IO%d/IO%d/IO%d).",
                          SDCARD_MOUNT_POINT,
                          attr->clk_pin,
                          attr->cmd_pin,
                          attr->dat0_pin,
                          attr->dat1_pin,
                          attr->dat2_pin,
                          attr->dat3_pin);
            return SDCARD_OK;
        }

        g_sdcard_state.card = NULL;
        PLATFORM_LOGW(LOG_TAG,
                      "SD card mount attempt %d/%d failed, err=0x%x.",
                      attempt,
                      SDCARD_MOUNT_ATTEMPTS,
                      (unsigned int)err);

        if (attempt < SDCARD_MOUNT_ATTEMPTS)
        {
            vTaskDelay(pdMS_TO_TICKS(SDCARD_MOUNT_RETRY_DELAY_MS));
        }
    }

    PLATFORM_LOGE(LOG_TAG,
                  "SD card not mounted at %s after %d attempts, err=0x%x (no card inserted or "
                  "wiring/bus problem).",
                  SDCARD_MOUNT_POINT,
                  SDCARD_MOUNT_ATTEMPTS,
                  (unsigned int)err);
    return SDCARD_ERR_MOUNT_FAILED;
}

void sdcardDeinit(void)
{
    if (!g_sdcard_state.mounted)
    {
        return;
    }

    /* esp_vfs_fat_sdcard_unmount() deinitializes the host slot and frees the
     * card structure, so a later sdcardInit() can re-init cleanly. */
    if (esp_vfs_fat_sdcard_unmount(SDCARD_MOUNT_POINT, g_sdcard_state.card) != ESP_OK)
    {
        PLATFORM_LOGW(LOG_TAG, "SD card unmount reported an error.");
    }

    g_sdcard_state.card = NULL;
    g_sdcard_state.mounted = 0;
    PLATFORM_LOGI(LOG_TAG, "SD card unmounted from %s.", SDCARD_MOUNT_POINT);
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
