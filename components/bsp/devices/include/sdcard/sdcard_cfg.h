#pragma once

/* New-board microSD (SDMMC 4-bit) wiring recorded exactly as given by the
 * user: CLK=IO36, CMD=IO37, DAT3=IO38, DAT2=IO39, DAT0=IO40, DAT1=IO41.
 *
 * HARDWARE CONFLICT (do not treat this wiring as validated): the module
 * datasheet (ESP32-S3-WROOM-1 datasheet v1.8, Table 3-1 note b, p12) states
 * that on Octal-SPI-PSRAM modules (ESP32-S3R8 / ESP32-S3R16V) pins IO35,
 * IO36 and IO37 are connected to the Octal SPI PSRAM and are not available
 * for other uses. This board runs Octal PSRAM, so CLK=IO36 / CMD=IO37
 * cannot work on this module variant. The pins are kept as given because
 * this config describes the board's wiring, not a validated bus. No PSRAM
 * sdkconfig was touched. No SD host/slot id is assigned here: the driver
 * hardcodes it (sdcard.c sets host.slot = SDMMC_HOST_SLOT_1).
 *
 * Driver: devices/sdcard/sdcard.c (SDMMC host + 4-bit slot, mounted at
 * "/sdcard") reads these pins through get_sdcard_attr_by_id() and refuses to
 * init while the Octal-PSRAM guard trips. No card-detect pin is known. */
enum SDCardAttributeID
{
    SDCARD_ATTR_ID_0,
    SDCARD_ATTR_ID_DEFAULT = SDCARD_ATTR_ID_0,
    SDCARD_ATTR_ID_MAX,
};

typedef struct SDCardAttribute
{
    int clk_pin;
    int cmd_pin;
    int dat0_pin;
    int dat1_pin;
    int dat2_pin;
    int dat3_pin;
} SDCardAttribute_t;

const SDCardAttribute_t *get_sdcard_attr_by_id(enum SDCardAttributeID idx);
