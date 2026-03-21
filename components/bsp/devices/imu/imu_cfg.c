#include <stddef.h>

#include "imu/imu_cfg.h"

typedef struct IMUSPIProbePolicyEntry
{
    enum IMUCommConfigID comm_cfg_id;
    const char *name;
} IMUSPIProbePolicyEntry;

static const IMUI2CAttribute_t g_imu_i2c_attr_list[] = {
    {
        .port_id = DEVICE_I2C_PORT_1,
        .port_cfg = {
            .mode = DEVICE_I2C_MODE_MASTER,
            .sda_pin = 4,
            .scl_pin = 5,
            .sda_pullup_en = 1,
            .scl_pullup_en = 1,
            .clk_speed_hz = 400000,
            .clk_flags = 0,
        },
        .rx_buf_size = 0,
        .tx_buf_size = 0,
        .intr_alloc_flags = 0,
        .ticks_to_wait = 50,
    },
};

static const uint8_t g_imu_i2c_default_dev_addr = 0x68;

static const IMUSPIAttribute_t g_imu_spi_attr_list[] = {
    {
        .bus_cfg = {
            .host_id = DEVICE_SPI_HOST_2,
            .sclk_pin = 4,
            .mosi_pin = 6,
            .miso_pin = 5,
            .quadwp_pin = -1,
            .quadhd_pin = -1,
            .max_transfer_size = 64,
            .flags = 0,
        },
        .dev_cfg = {
            .cs_pin = 7,
            .clock_hz = 1000000,
            .mode = DEVICE_SPI_MODE_0,
            .queue_size = 1,
            .flags = 0,
            .command_bits = 0,
            .address_bits = 0,
            .cs_ena_pretrans = 0,
            .cs_ena_posttrans = 0,
        },
        .ticks_to_wait = 50,
    },
    {
        .bus_cfg = {
            .host_id = DEVICE_SPI_HOST_2,
            .sclk_pin = 4,
            .mosi_pin = 5,
            .miso_pin = 6,
            .quadwp_pin = -1,
            .quadhd_pin = -1,
            .max_transfer_size = 64,
            .flags = 0,
        },
        .dev_cfg = {
            .cs_pin = 7,
            .clock_hz = 1000000,
            .mode = DEVICE_SPI_MODE_0,
            .queue_size = 1,
            .flags = 0,
            .command_bits = 0,
            .address_bits = 0,
            .cs_ena_pretrans = 0,
            .cs_ena_posttrans = 0,
        },
        .ticks_to_wait = 50,
    },
};

static const IMUCommConfig g_imu_comm_cfg_list[] = {
    {
        .type = IMU_COMM_TYPE_SPI,
        .i2c_attr = NULL,
        .i2c_dev_addr = 0,
        .spi_attr = &g_imu_spi_attr_list[IMU_SPI_ATTR_ID_PRIMARY],
    },
    {
        .type = IMU_COMM_TYPE_SPI,
        .i2c_attr = NULL,
        .i2c_dev_addr = 0,
        .spi_attr = &g_imu_spi_attr_list[IMU_SPI_ATTR_ID_SWAPPED],
    },
    {
        .type = IMU_COMM_TYPE_I2C,
        .i2c_attr = &g_imu_i2c_attr_list[IMU_I2C_ATTR_ID_DEFAULT],
        .i2c_dev_addr = 0x68,
        .spi_attr = NULL,
    },
};

static const IMUSPIProbePolicyEntry g_imu_spi_probe_policy_list[] = {
    [IMU_SPI_PROBE_POLICY_PRIMARY] = {
        .comm_cfg_id = IMU_COMM_CFG_SPI_PRIMARY,
        .name = "SPI_PRIMARY",
    },
    [IMU_SPI_PROBE_POLICY_SWAPPED_FALLBACK] = {
        .comm_cfg_id = IMU_COMM_CFG_SPI_SWAPPED,
        .name = "SPI_SWAPPED",
    },
};

const IMUI2CAttribute_t *get_imu_i2c_attr_by_id(const enum IMUI2CAttributeID idx)
{
    if (idx >= IMU_I2C_ATTR_ID_MAX)
    {
        return NULL;
    }

    return &g_imu_i2c_attr_list[idx];
}

uint8_t get_imu_i2c_default_dev_addr(void)
{
    return g_imu_i2c_default_dev_addr;
}

const IMUSPIAttribute_t *get_imu_spi_attr_by_id(const enum IMUSPIAttributeID idx)
{
    if (idx >= IMU_SPI_ATTR_ID_MAX)
    {
        return NULL;
    }

    return &g_imu_spi_attr_list[idx];
}

enum IMUCommConfigID get_imu_spi_probe_cfg_id(const enum IMUSPIProbePolicyID idx)
{
    if (idx >= IMU_SPI_PROBE_POLICY_MAX)
    {
        return IMU_COMM_CFG_MAX;
    }

    return g_imu_spi_probe_policy_list[idx].comm_cfg_id;
}

const char *get_imu_spi_probe_name(const enum IMUSPIProbePolicyID idx)
{
    if (idx >= IMU_SPI_PROBE_POLICY_MAX)
    {
        return "UNKNOWN";
    }

    return g_imu_spi_probe_policy_list[idx].name;
}

const IMUCommConfig *get_imu_comm_cfg_by_id(const enum IMUCommConfigID idx)
{
    if (idx >= IMU_COMM_CFG_MAX)
    {
        return NULL;
    }

    return &g_imu_comm_cfg_list[idx];
}
