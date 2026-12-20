#pragma once

#include <stdint.h>

#include "drv_i2c.h"
#include "drv_spi.h"

enum IMUCommType
{
    IMU_COMM_TYPE_I2C,
    IMU_COMM_TYPE_SPI,
};

enum IMUI2CAttributeID
{
    IMU_I2C_ATTR_ID_0 = 0,
    IMU_I2C_ATTR_ID_MAX,
    IMU_I2C_ATTR_ID_DEFAULT = IMU_I2C_ATTR_ID_0,
};

enum IMUSPIAttributeID
{
    IMU_SPI_ATTR_ID_PRIMARY = 0,
    IMU_SPI_ATTR_ID_SWAPPED,
    IMU_SPI_ATTR_ID_CUSTOM_BOARD,
    IMU_SPI_ATTR_ID_MAX,
    IMU_SPI_ATTR_ID_DEFAULT = IMU_SPI_ATTR_ID_PRIMARY,
};

enum IMUCommConfigID
{
    IMU_COMM_CFG_SPI_PRIMARY = 0,
    IMU_COMM_CFG_SPI_SWAPPED,
    IMU_COMM_CFG_I2C,
    IMU_COMM_CFG_SPI_CUSTOM_BOARD,
    IMU_COMM_CFG_MAX,
    /* Board communication path: the GY-91 socket is wired for I2C on
     * SDA=IO6/SCL=IO5, which leaves SPI2 free for the TF card. The device
     * currently fitted there enumerates as an ICM-42688-P (WHO_AM_I=0x47),
     * so the generic probe dispatches it to the ICM driver. SPI pin maps
     * remain available as legacy configurations but are not probed. */
    IMU_COMM_CFG_DEFAULT = IMU_COMM_CFG_I2C,
};

typedef struct I2CAttribute IMUI2CAttribute_t;
typedef struct SPIAttribute IMUSPIAttribute_t;

typedef struct IMUCommConfig
{
    enum IMUCommType type;
    const IMUI2CAttribute_t *i2c_attr;
    uint8_t i2c_dev_addr;
    const IMUSPIAttribute_t *spi_attr;
    /* Board strap nets for an I2C device, or -1 when the map has none.
     * iface_sel is driven high to put a shared SPI/I2C device on its I2C
     * interface; addr_sel is driven low to select the configured 7-bit
     * address (AP_AD0=0). */
    int i2c_iface_sel_pin;
    int i2c_addr_sel_pin;
} IMUCommConfig;

/* Applies the optional board straps above before the I2C bus is touched.
 * It is idempotent and does nothing for non-I2C communication configs. */
void imu_comm_prepare_i2c_straps(const IMUCommConfig *comm_cfg);

const IMUI2CAttribute_t *get_imu_i2c_attr_by_id(enum IMUI2CAttributeID idx);
uint8_t get_imu_i2c_default_dev_addr(void);

const IMUSPIAttribute_t *get_imu_spi_attr_by_id(enum IMUSPIAttributeID idx);

const IMUCommConfig *get_imu_comm_cfg_by_id(enum IMUCommConfigID idx);
