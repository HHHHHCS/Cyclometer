#include <stddef.h>

#include "display/default.h"

#include "display.h"

int display_dev_init(const enum DisplayDevID dev_id)
{
    switch (dev_id)
    {
        case DISPLAY_DEV_0:
        {
            return display_default_init();
        }
        default:
        {
            return 1;
        }
    }
}

void display_dev_deinit(const enum DisplayDevID dev_id)
{
    switch (dev_id)
    {
        case DISPLAY_DEV_0:
        {
            display_default_deinit();
            return;
        }
        default:
        {
            return;
        }
    }
}

int display_dev_clear(const enum DisplayDevID dev_id)
{
    switch (dev_id)
    {
        case DISPLAY_DEV_0:
        {
            return display_default_clear();
        }
        default:
        {
            return 1;
        }
    }
}

int display_dev_render_text(const enum DisplayDevID dev_id,
                            const DisplayTextFrame *frame)
{
    if (frame == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case DISPLAY_DEV_0:
        {
            return display_default_render_text(frame);
        }
        default:
        {
            return 2;
        }
    }
}

int display_dev_get_resolution(const enum DisplayDevID dev_id,
                               uint16_t *width,
                               uint16_t *height)
{
    if (width == NULL || height == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case DISPLAY_DEV_0:
        {
            return display_default_get_resolution(width, height);
        }
        default:
        {
            return 2;
        }
    }
}

int display_dev_draw_bitmap(const enum DisplayDevID dev_id,
                            uint16_t x_start,
                            uint16_t y_start,
                            uint16_t x_end,
                            uint16_t y_end,
                            const uint16_t *rgb565_data)
{
    if (rgb565_data == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case DISPLAY_DEV_0:
        {
            return display_default_draw_bitmap(x_start,
                                               y_start,
                                               x_end,
                                               y_end,
                                               rgb565_data);
        }
        default:
        {
            return 2;
        }
    }
}

int display_dev_submit_mono_region(const enum DisplayDevID dev_id,
                                   const uint16_t x_start,
                                   const uint16_t y_start,
                                   const uint16_t x_end,
                                   const uint16_t y_end,
                                   const uint8_t *mono_bits,
                                   const uint16_t mono_row_bytes,
                                   const uint8_t bit1_is_white)
{
    if (mono_bits == NULL || mono_row_bytes == 0)
    {
        return 1;
    }

    switch (dev_id)
    {
        case DISPLAY_DEV_0:
        {
            return display_default_submit_mono_region(x_start,
                                                      y_start,
                                                      x_end,
                                                      y_end,
                                                      mono_bits,
                                                      mono_row_bytes,
                                                      bit1_is_white);
        }
        default:
        {
            return 2;
        }
    }
}

int display_dev_set_backlight(const enum DisplayDevID dev_id,
                              const uint8_t percent)
{
    switch (dev_id)
    {
        case DISPLAY_DEV_0:
        {
            return display_default_set_backlight(percent);
        }
        default:
        {
            return 2;
        }
    }
}

int display_dev_commit(const enum DisplayDevID dev_id,
                       const enum DisplayRefreshMode refresh_mode)
{
    switch (dev_id)
    {
        case DISPLAY_DEV_0:
        {
            return display_default_commit(refresh_mode);
        }
        default:
        {
            return 1;
        }
    }
}
