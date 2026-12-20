#include <stddef.h>

#include "driver/gpio.h"

#include "imu/imu_cfg.h"
#include "platform_abstraction/platform_time.h"

enum
{
    IMU_STRAP_PIN_NONE = -1,
    /* The module fitted in the GY-91 socket is an ICM-42688-P. IO4 is its
     * interface-select (CS) net and must be driven high for I2C; leaving it
     * at its reset/floating level keeps the part off the I2C bus. IO7 is
     * AP_AD0/SDO and is strapped low for the configured 0x68 address. */
    IMU_I2C_IFACE_SEL_PIN = 4,
    IMU_I2C_ADDR_SEL_PIN = 7,
};

static const IMUI2CAttribute_t g_imu_i2c_attr_list[] = {
    {
        .port_id = DEVICE_I2C_PORT_1,
        .port_cfg = {
            .mode = DEVICE_I2C_MODE_MASTER,
            .sda_pin = 6,
            .scl_pin = 5,
            .sda_pullup_en = 1,
            .scl_pullup_en = 1,
            .clk_speed_hz = 100000,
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
    {
        .bus_cfg = {
            .host_id = DEVICE_SPI_HOST_2,
            .sclk_pin = 5,
            .mosi_pin = 6,
            .miso_pin = 7,
            .quadwp_pin = -1,
            .quadhd_pin = -1,
            .max_transfer_size = 64,
            .flags = 0,
        },
        .dev_cfg = {
            .cs_pin = 4,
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
        .i2c_iface_sel_pin = IMU_STRAP_PIN_NONE,
        .i2c_addr_sel_pin = IMU_STRAP_PIN_NONE,
    },
    {
        .type = IMU_COMM_TYPE_SPI,
        .i2c_attr = NULL,
        .i2c_dev_addr = 0,
        .spi_attr = &g_imu_spi_attr_list[IMU_SPI_ATTR_ID_SWAPPED],
        .i2c_iface_sel_pin = IMU_STRAP_PIN_NONE,
        .i2c_addr_sel_pin = IMU_STRAP_PIN_NONE,
    },
    {
        .type = IMU_COMM_TYPE_I2C,
        .i2c_attr = &g_imu_i2c_attr_list[IMU_I2C_ATTR_ID_DEFAULT],
        .i2c_dev_addr = 0x68,
        .spi_attr = NULL,
        .i2c_iface_sel_pin = IMU_I2C_IFACE_SEL_PIN,
        .i2c_addr_sel_pin = IMU_I2C_ADDR_SEL_PIN,
    },
    {
        .type = IMU_COMM_TYPE_SPI,
        .i2c_attr = NULL,
        .i2c_dev_addr = 0,
        .spi_attr = &g_imu_spi_attr_list[IMU_SPI_ATTR_ID_CUSTOM_BOARD],
        .i2c_iface_sel_pin = IMU_STRAP_PIN_NONE,
        .i2c_addr_sel_pin = IMU_STRAP_PIN_NONE,
    },
};

void imu_comm_prepare_i2c_straps(const IMUCommConfig *comm_cfg)
{
    int configured = 0;

    if (comm_cfg == NULL || comm_cfg->type != IMU_COMM_TYPE_I2C)
    {
        return;
    }

    if (comm_cfg->i2c_iface_sel_pin >= 0)
    {
        const gpio_num_t gpio =
            (gpio_num_t)comm_cfg->i2c_iface_sel_pin;
        gpio_reset_pin(gpio);
        gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
        gpio_set_level(gpio, 1);
        configured = 1;
    }

    if (comm_cfg->i2c_addr_sel_pin >= 0)
    {
        const gpio_num_t gpio =
            (gpio_num_t)comm_cfg->i2c_addr_sel_pin;
        gpio_reset_pin(gpio);
        gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
        gpio_set_level(gpio, 0);
        configured = 1;
    }

    if (configured)
    {
        /* Let the interface-select level settle before the first START. */
        platformDelayMs(2);
    }
}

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

const IMUCommConfig *get_imu_comm_cfg_by_id(const enum IMUCommConfigID idx)
{
    if (idx >= IMU_COMM_CFG_MAX)
    {
        return NULL;
    }

    return &g_imu_comm_cfg_list[idx];
}
