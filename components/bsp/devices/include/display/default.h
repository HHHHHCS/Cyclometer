#pragma once

#include "display.h"

#ifdef __cplusplus
extern "C" {
#endif

int display_default_init(void);
void display_default_deinit(void);
int display_default_clear(void);
int display_default_render_text(const DisplayTextFrame *frame);
int display_default_get_resolution(uint16_t *width,
                                   uint16_t *height);
int display_default_draw_bitmap(uint16_t x_start,
                                uint16_t y_start,
                                uint16_t x_end,
                                uint16_t y_end,
                                const uint16_t *rgb565_data);
int display_default_set_backlight(uint8_t percent);
int display_default_submit_mono_region(uint16_t x_start,
                                       uint16_t y_start,
                                       uint16_t x_end,
                                       uint16_t y_end,
                                       const uint8_t *mono_bits,
                                       uint16_t mono_row_bytes,
                                       uint8_t bit1_is_white);
int display_default_commit(enum DisplayRefreshMode refresh_mode);

#ifdef __cplusplus
}
#endif
