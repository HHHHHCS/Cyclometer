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
    IMU_SPI_ATTR_ID_MAX,
    IMU_SPI_ATTR_ID_DEFAULT = IMU_SPI_ATTR_ID_PRIMARY,
};

enum IMUCommConfigID
{
    IMU_COMM_CFG_SPI_PRIMARY = 0,
    IMU_COMM_CFG_SPI_SWAPPED,
    IMU_COMM_CFG_I2C,
    IMU_COMM_CFG_MAX,
    IMU_COMM_CFG_DEFAULT = IMU_COMM_CFG_SPI_PRIMARY,
};

enum IMUSPIProbePolicyID
{
    IMU_SPI_PROBE_POLICY_PRIMARY = 0,
    IMU_SPI_PROBE_POLICY_SWAPPED_FALLBACK,
    IMU_SPI_PROBE_POLICY_MAX,
};

typedef struct I2CAttribute IMUI2CAttribute_t;
typedef struct SPIAttribute IMUSPIAttribute_t;

typedef struct IMUCommConfig
{
    enum IMUCommType type;
    const IMUI2CAttribute_t *i2c_attr;
    uint8_t i2c_dev_addr;
    const IMUSPIAttribute_t *spi_attr;
} IMUCommConfig;

const IMUI2CAttribute_t *get_imu_i2c_attr_by_id(enum IMUI2CAttributeID idx);
uint8_t get_imu_i2c_default_dev_addr(void);

const IMUSPIAttribute_t *get_imu_spi_attr_by_id(enum IMUSPIAttributeID idx);

enum IMUCommConfigID get_imu_spi_probe_cfg_id(enum IMUSPIProbePolicyID idx);
const char *get_imu_spi_probe_name(enum IMUSPIProbePolicyID idx);

const IMUCommConfig *get_imu_comm_cfg_by_id(enum IMUCommConfigID idx);
