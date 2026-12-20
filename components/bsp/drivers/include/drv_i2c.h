#pragma once

#include <stdint.h>

typedef int32_t DeviceI2CPortId;

enum
{
    DEVICE_I2C_PORT_0 = 0,
    DEVICE_I2C_PORT_1 = 1,
    /* Logical port routed to the software (bit-bang) backend in drv_i2c_sw.c
     * instead of a hardware I2C controller, e.g. the AK09918 magnetometer on
     * the new board (SCL = IO9, SDA = IO10). */
    DEVICE_I2C_PORT_2 = 2,
};

enum DeviceI2CMode
{
    DEVICE_I2C_MODE_MASTER = 0,
};

struct DeviceI2CConfig
{
    enum DeviceI2CMode mode;
    int sda_pin;
    int scl_pin;
    uint8_t sda_pullup_en;
    uint8_t scl_pullup_en;
    uint32_t clk_speed_hz;
    uint32_t clk_flags;
};

#define DEFAULT_I2C_CONFIG { \
    .mode = DEVICE_I2C_MODE_MASTER, \
    .sda_pullup_en = 1, \
    .scl_pullup_en = 1, \
    .clk_speed_hz = 400000, \
    .clk_flags = 0, \
}

struct I2CAttribute
{
    DeviceI2CPortId port_id;
    struct DeviceI2CConfig port_cfg;

    uint32_t rx_buf_size;
    uint32_t tx_buf_size;

    int intr_alloc_flags;
    uint32_t ticks_to_wait;
};

int device_i2c_init(const struct I2CAttribute *attr);
void device_i2c_deinit(const struct I2CAttribute *attr);

int device_i2c_write(const struct I2CAttribute *attr,
                     uint8_t dev_addr,
                     const uint8_t *data,
                     uint32_t data_len);

int device_i2c_read(const struct I2CAttribute *attr,
                    uint8_t dev_addr,
                    uint8_t *data,
                    uint32_t data_len);

int device_i2c_write_read(const struct I2CAttribute *attr,
                          uint8_t dev_addr,
                          const uint8_t *write_data,
                          uint32_t write_data_len,
                          uint8_t *read_data,
                          uint32_t read_data_len);
