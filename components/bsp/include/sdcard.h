#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Board microSD/TF card public API, SPI mode (1-bit SD over SPI).
 *
 * The card is mounted at SDCARD_MOUNT_POINT ("/sdcard") and must not reuse
 * "/data", which is the internal-flash FAT partition owned by
 * devices/storage/default.c. Pin assignment comes from get_sdcard_attr_by_id()
 * (devices/sdcard/sdcard_cfg.c), never from a second hard-coded pin table.
 *
 * Wiring (2026-12-20 rewire): card DO=IO40 (host MISO), DI=IO41 (host MOSI),
 * CLK=IO39, CS=IO38. These pins are outside the Octal-PSRAM pad window
 * IO33-IO37. The guard in sdcard.c remains so a future pin plan cannot
 * accidentally drive IO33-IO37 while Octal PSRAM is enabled.
 *
 * Host note: SDSPI needs one ESP32-S3 general-purpose SPI host. The driver
 * owns SPI2_HOST (GY-91 now uses I2C1 SDA=IO6/SCL=IO5, ST7789 uses SPI3). If SPI2 is already
 * owned by another SPI bus, sdcardInit() fails with SDCARD_ERR_SPI_BUS_INIT
 * instead of disturbing it. */

#define SDCARD_MOUNT_POINT "/sdcard"

enum SdCardStatus
{
    SDCARD_OK = 0,
    SDCARD_ERR_INVALID_ARG = 1,
    SDCARD_ERR_CONFIG_MISSING = 2,
    SDCARD_ERR_PSRAM_PIN_CONFLICT = 3,
    SDCARD_ERR_MOUNT_FAILED = 4,
    SDCARD_ERR_NOT_MOUNTED = 5,
    SDCARD_ERR_SPI_BUS_INIT = 6,
};

/* Initializes the SPI host, probes the card in SPI mode and mounts its FAT
 * filesystem. Safe to call twice: a second call returns SDCARD_OK while the
 * card stays mounted. On mount failure the SPI bus is released again, so the
 * call can be retried after a card is inserted. This is the boot-time,
 * verbose entry point; runtime insertion/removal is handled by
 * sdcardHotplugPoll(). */
int sdcardInit(void);

/* Periodic hot-plug poll. Call from one supervisor task (for example once
 * per second). While mounted it checks card presence with CMD13 (read-only,
 * no filesystem writes) and unmounts/releases the bus after several
 * consecutive failures. While unmounted it quietly retries probing with a
 * 0.5-2 s backoff and mounts a newly inserted card. format_if_mount_failed
 * stays false in every path. Returns 1 when the card is mounted after the
 * poll, otherwise 0. Not thread-safe against concurrent filesystem I/O. */
int sdcardHotplugPoll(void);

/* Unmounts the filesystem and releases the SD SPI device and SPI bus. */
void sdcardDeinit(void);

/* Returns 1 while a card is mounted, otherwise 0. */
int sdcardIsMounted(void);

/* Returns SDCARD_OK and the mount point when a card is mounted. */
int sdcardGetMountPoint(const char **mount_point);

#ifdef __cplusplus
}
#endif
