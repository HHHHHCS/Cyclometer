#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* New-board microSD (SDMMC 4-bit) public API.
 *
 * The card is mounted at SDCARD_MOUNT_POINT ("/sdcard") and must not reuse
 * "/data", which is the internal-flash FAT partition owned by
 * devices/storage/default.c. Pin assignment comes from get_sdcard_attr_by_id()
 * (devices/sdcard/sdcard_cfg.c), never from a second hard-coded pin table.
 *
 * Hardware guard: this repo builds an Octal-PSRAM ESP32-S3-WROOM-1U N16R8, and
 * the recorded wiring uses IO36/IO37, which the module bonds to the in-package
 * Octal PSRAM (ESP32-S3-WROOM-1 datasheet v1.8, Table 3-1 note b, p.12).
 * sdcardInit() therefore refuses to start SDMMC on IO33-IO37 unless
 * SDCARD_ALLOW_PSRAM_PIN_CONFLICT is explicitly set to 1. */

#define SDCARD_MOUNT_POINT "/sdcard"

enum SdCardStatus
{
    SDCARD_OK = 0,
    SDCARD_ERR_INVALID_ARG = 1,
    SDCARD_ERR_CONFIG_MISSING = 2,
    SDCARD_ERR_PSRAM_PIN_CONFLICT = 3,
    SDCARD_ERR_MOUNT_FAILED = 4,
    SDCARD_ERR_NOT_MOUNTED = 5,
};

/* Initializes the SDMMC host and mounts the card. Safe to call twice: a second
 * call returns SDCARD_OK while the card stays mounted. On failure the host is
 * released again, so the call can be retried after a card is inserted. */
int sdcardInit(void);

/* Unmounts the filesystem and releases the SDMMC host/slot. */
void sdcardDeinit(void);

/* Returns 1 while a card is mounted, otherwise 0. */
int sdcardIsMounted(void);

/* Returns SDCARD_OK and the mount point when a card is mounted. */
int sdcardGetMountPoint(const char **mount_point);

#ifdef __cplusplus
}
#endif
