#include <stddef.h>

#include "mag/mag_cfg.h"

static const MagAttribute_t g_mag_attr_list[] =
{
    {
        .i2c_attr = {
            .port_id = MAG_I2C_PORT_ID,
            .port_cfg = {
                .mode = DEVICE_I2C_MODE_MASTER,
                .sda_pin = 10,
                .scl_pin = 9,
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
        .i2c_addr_7bit = MAG_AK09918_I2C_ADDR_7BIT,
    },
};
static const size_t g_mag_attr_num = sizeof(g_mag_attr_list) /
                                     sizeof(MagAttribute_t);

static const uint8_t g_mag_probe_addr_list[] =
{
    MAG_AK09918_I2C_ADDR_7BIT,
#if MAG_AK09918_I2C_ADDR_7BIT != 0x0D
    0x0D,
#endif
};

const uint8_t *get_mag_probe_addr_list(void)
{
    return g_mag_probe_addr_list;
}

uint32_t get_mag_probe_addr_count(void)
{
    return (uint32_t)(sizeof(g_mag_probe_addr_list) /
                      sizeof(g_mag_probe_addr_list[0]));
}

const MagAttribute_t *get_mag_attr_by_id(const enum MagAttributeID idx)
{
    if (idx >= g_mag_attr_num)
    {
        return NULL;
    }

    return &g_mag_attr_list[idx];
}
