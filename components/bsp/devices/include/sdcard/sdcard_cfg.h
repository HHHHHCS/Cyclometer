#pragma once

/* Board microSD/TF wiring: SPI mode, recorded from the user's rewire on
 * 2026-12-20 (the earlier SDMMC 4-bit CLK=IO36 / CMD=IO37 wiring is gone).
 *
 * The names below are from the card's point of view:
 *   CLK = IO39  clock from the host
 *   DI  = IO41  card Data In  <- host MOSI
 *   DO  = IO40  card Data Out -> host MISO
 *   CS  = IO38  chip select, active low (card DAT3 in SPI mode)
 *
 * IO38-IO41 are outside the IO33-IO37 in-package Octal PSRAM window, so this
 * wiring no longer trips the PSRAM pad guard. No card-detect or write-protect
 * pin is wired.
 *
 * Driver: devices/sdcard/sdcard.c (SD SPI host, mounted at "/sdcard") reads
 * these pins through get_sdcard_attr_by_id(). */
enum SDCardAttributeID
{
    SDCARD_ATTR_ID_0,
    SDCARD_ATTR_ID_DEFAULT = SDCARD_ATTR_ID_0,
    SDCARD_ATTR_ID_MAX,
};

typedef struct SDCardAttribute
{
    int clk_pin;
    int mosi_pin;
    int miso_pin;
    int cs_pin;
} SDCardAttribute_t;

const SDCardAttribute_t *get_sdcard_attr_by_id(enum SDCardAttributeID idx);
