#pragma once

#include "drv_i2c.h"

/* Magnetometer (AK09918) runs on its own I2C bus:
 *   SCL = IO9, SDA = IO10.
 * Logical I2C port id DEVICE_I2C_PORT_2 is routed by drv_i2c.c to the
 * software (bit-bang) backend (drv_i2c_sw.c) instead of a hardware I2C
 * controller: the ESP32-S3 exposes only two hardware controllers and both
 * are already taken (DEVICE_I2C_PORT_0 = XL9555 keys/reset,
 * DEVICE_I2C_PORT_1 = IMU). */

/* AK09918 7-bit I2C slave address.
 * 0x0C is the address commonly documented for the AK09918, but the actual
 * strap on this board has NOT been verified against hardware. Keep it as an
 * overridable config macro and re-check with the schematic or a bus scan.
 * 需与硬件确认。 */
#ifndef MAG_AK09918_I2C_ADDR_7BIT
#define MAG_AK09918_I2C_ADDR_7BIT (0x0C)
#endif

/* Bring-up probe list. The AK09918 / AK09911 family shares the 7-bit address
 * 0x0C on most breakouts, but the board strap is unconfirmed (未证实), so
 * mag_default_init() probes every candidate below and uses whatever ACKs.
 * The list starts with MAG_AK09918_I2C_ADDR_7BIT so a board can override the
 * preferred address at build time. */
const uint8_t *get_mag_probe_addr_list(void);
uint32_t get_mag_probe_addr_count(void);

enum
{
    MAG_I2C_PORT_ID = DEVICE_I2C_PORT_2,
};

enum MagAttributeID
{
    MAG_ATTR_ID_0,
    MAG_ATTR_ID_DEFAULT = MAG_ATTR_ID_0,
    MAG_ATTR_ID_MAX,
};

typedef struct MagAttribute
{
    struct I2CAttribute i2c_attr;
    uint8_t i2c_addr_7bit;
} MagAttribute_t;

const MagAttribute_t *get_mag_attr_by_id(enum MagAttributeID idx);
