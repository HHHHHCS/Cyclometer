#include <stddef.h>

#include "display/display_cfg.h"

static const DisplayI2CAttribute_t g_display_i2c_attr_list[] = {
    {
        .port_id = DEVICE_I2C_PORT_0,
        .port_cfg = {
            .mode = DEVICE_I2C_MODE_MASTER,
            .sda_pin = 41,
            .scl_pin = 42,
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

static const uint8_t g_display_i2c_default_dev_addr = 0x20;

const DisplayI2CAttribute_t *get_display_i2c_attr_by_id(
    const enum DisplayI2CAttributeID idx)
{
    if (idx >= DISPLAY_I2C_ATTR_ID_MAX)
    {
        return NULL;
    }

    return &g_display_i2c_attr_list[idx];
}

uint8_t get_display_i2c_default_dev_addr(void)
{
    return g_display_i2c_default_dev_addr;
}
