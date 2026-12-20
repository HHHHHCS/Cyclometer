#include <stddef.h>

#include "display/default.h"

#include "display/display_cfg.h"
#include "display/st7789.h"

/* LVGL/text handover state. The ST7789 panel handles, the XL9555 reference and
 * the panel power/reset sequence now live in display/st7789/st7789.c; this
 * module only tracks the text-frame handover and forwards the panel blits. */
struct DisplayTextState
{
    uint8_t initialized;
    uint8_t has_last_frame;
    DisplayTextFrame last_frame;
};

static struct DisplayTextState g_display_state = {0};

int display_default_init(void)
{
    const int panel_ret = st7789_panel_init(
        get_display_i2c_attr_by_id(DISPLAY_I2C_ATTR_ID_DEFAULT),
        get_display_i2c_default_dev_addr());

    if (panel_ret != 0)
    {
        return panel_ret;
    }

    g_display_state.initialized = 1;
    g_display_state.has_last_frame = 0;
    return 0;
}

void display_default_deinit(void)
{
    st7789_panel_deinit();
    g_display_state.initialized = 0;
    g_display_state.has_last_frame = 0;
}

int display_default_clear(void)
{
    if (!g_display_state.initialized)
    {
        return 2;
    }

    if (st7789_panel_fill(0x0000) != 0)
    {
        return 3;
    }

    g_display_state.has_last_frame = 0;
    return 0;
}

int display_default_render_text(const DisplayTextFrame *frame)
{
    if (frame == NULL)
    {
        return 1;
    }

    if (!g_display_state.initialized)
    {
        return 2;
    }

    if (!g_display_state.has_last_frame)
    {
        if (st7789_panel_fill(0xFFFF) != 0)
        {
            return 3;
        }
    }

    g_display_state.last_frame = *frame;
    g_display_state.has_last_frame = 1;
    return 0;
}

int display_default_get_resolution(uint16_t *width,
                                   uint16_t *height)
{
    return st7789_panel_get_resolution(width, height);
}

int display_default_draw_bitmap(uint16_t x_start,
                                uint16_t y_start,
                                uint16_t x_end,
                                uint16_t y_end,
                                const uint16_t *rgb565_data)
{
    return st7789_panel_draw_bitmap(x_start,
                                    y_start,
                                    x_end,
                                    y_end,
                                    rgb565_data);
}

int display_default_set_backlight(const uint8_t percent)
{
    if (!g_display_state.initialized)
    {
        return 2;
    }

    return st7789_panel_set_backlight(percent);
}

int display_default_submit_mono_region(uint16_t x_start,
                                       uint16_t y_start,
                                       uint16_t x_end,
                                       uint16_t y_end,
                                       const uint8_t *mono_bits,
                                       uint16_t mono_row_bytes,
                                       uint8_t bit1_is_white)
{
    return st7789_panel_submit_mono_region(x_start,
                                           y_start,
                                           x_end,
                                           y_end,
                                           mono_bits,
                                           mono_row_bytes,
                                           bit1_is_white);
}

int display_default_commit(const enum DisplayRefreshMode refresh_mode)
{
    (void)refresh_mode;
    return 0;
}
