#include "display/default.h"

#include "display/display_cfg.h"
#include "display/i2c_text_display.h"

int display_default_init(void)
{
    return i2c_text_display_init(
        get_display_i2c_attr_by_id(DISPLAY_I2C_ATTR_ID_DEFAULT),
        get_display_i2c_default_dev_addr());
}

void display_default_deinit(void)
{
    i2c_text_display_deinit(
        get_display_i2c_attr_by_id(DISPLAY_I2C_ATTR_ID_DEFAULT));
}

int display_default_clear(void)
{
    return i2c_text_display_clear(
        get_display_i2c_attr_by_id(DISPLAY_I2C_ATTR_ID_DEFAULT),
        get_display_i2c_default_dev_addr());
}

int display_default_render_text(const DisplayTextFrame *frame)
{
    return i2c_text_display_render_text(
        get_display_i2c_attr_by_id(DISPLAY_I2C_ATTR_ID_DEFAULT),
        get_display_i2c_default_dev_addr(),
        frame);
}

int display_default_get_resolution(uint16_t *width,
                                   uint16_t *height)
{
    return i2c_text_display_get_resolution(width, height);
}

int display_default_draw_bitmap(uint16_t x_start,
                                uint16_t y_start,
                                uint16_t x_end,
                                uint16_t y_end,
                                const uint16_t *rgb565_data)
{
    return i2c_text_display_draw_bitmap(
        get_display_i2c_attr_by_id(DISPLAY_I2C_ATTR_ID_DEFAULT),
        get_display_i2c_default_dev_addr(),
        x_start,
        y_start,
        x_end,
        y_end,
        rgb565_data);
}

int display_default_submit_mono_region(uint16_t x_start,
                                       uint16_t y_start,
                                       uint16_t x_end,
                                       uint16_t y_end,
                                       const uint8_t *mono_bits,
                                       uint16_t mono_row_bytes,
                                       uint8_t bit1_is_white)
{
    return i2c_text_display_submit_mono_region(
        get_display_i2c_attr_by_id(DISPLAY_I2C_ATTR_ID_DEFAULT),
        get_display_i2c_default_dev_addr(),
        x_start,
        y_start,
        x_end,
        y_end,
        mono_bits,
        mono_row_bytes,
        bit1_is_white);
}

int display_default_commit(const enum DisplayRefreshMode refresh_mode)
{
    return i2c_text_display_commit(refresh_mode);
}
