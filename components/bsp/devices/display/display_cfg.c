#include <stddef.h>

#include "display/display_cfg.h"

static const DisplayI2CAttribute_t g_display_i2c_attr_list[] = {
    {
        .port_id = DEVICE_I2C_PORT_0,
        .port_cfg = {
            .mode = DEVICE_I2C_MODE_MASTER,
            .sda_pin = 12,
            .scl_pin = 11,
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

static const DisplayPanelAttribute_t g_display_panel_attr_list[] = {
    {
        .bl_pwm_pin = 45,
    },
};

static const size_t g_display_panel_attr_num =
    sizeof(g_display_panel_attr_list) / sizeof(DisplayPanelAttribute_t);

static const DisplayXl9555Attribute_t g_display_xl9555_attr_list[] = {
    {
        /* New board: LCD reset moved to XL9555 port-0 P06. */
        .lcd_reset_mask = 1u << 6,
        /* 1 = input. P00..P05 keys are inputs owned by the key-input driver;
         * the display only checks that its own bit does not collide with them,
         * so the key-mask derived direction byte in input/default.c stays in
         * sync with this shared word. */
        .port0_config = 0x3F,
    },
};

static const size_t g_display_xl9555_attr_num =
    sizeof(g_display_xl9555_attr_list) / sizeof(DisplayXl9555Attribute_t);

const DisplayI2CAttribute_t *get_display_i2c_attr_by_id(
    const enum DisplayI2CAttributeID idx)
{
    if (idx >= DISPLAY_I2C_ATTR_ID_MAX)
    {
        return NULL;
    }

    return &g_display_i2c_attr_list[idx];
}

const DisplayPanelAttribute_t *get_display_panel_attr_by_id(
    const enum DisplayPanelAttributeID idx)
{
    if (idx >= g_display_panel_attr_num)
    {
        return NULL;
    }

    return &g_display_panel_attr_list[idx];
}

const DisplayXl9555Attribute_t *get_display_xl9555_attr_by_id(
    const enum DisplayXl9555AttributeID idx)
{
    if (idx >= g_display_xl9555_attr_num)
    {
        return NULL;
    }

    return &g_display_xl9555_attr_list[idx];
}

uint8_t get_display_i2c_default_dev_addr(void)
{
    return g_display_i2c_default_dev_addr;
}

int get_display_lcd_bl_pwm_pin(void)
{
    return get_display_panel_attr_by_id(DISPLAY_PANEL_ATTR_ID_DEFAULT)
        ->bl_pwm_pin;
}
