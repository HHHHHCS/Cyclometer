#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum DisplayDevID
{
    DISPLAY_DEV_0,
    DISPLAY_DEV_ID_MAX,
};

enum DisplayRefreshMode
{
    DISPLAY_REFRESH_MODE_PARTIAL = 0,
    DISPLAY_REFRESH_MODE_FULL,
};

enum
{
    DISPLAY_TEXT_MAX_LINES = 6,
    DISPLAY_TEXT_LINE_MAX_LEN = 32,
};

typedef struct DisplayTextFrame
{
    uint8_t line_count;
    char lines[DISPLAY_TEXT_MAX_LINES][DISPLAY_TEXT_LINE_MAX_LEN];
} DisplayTextFrame;

int display_dev_init(enum DisplayDevID dev_id);
void display_dev_deinit(enum DisplayDevID dev_id);
int display_dev_clear(enum DisplayDevID dev_id);
int display_dev_render_text(enum DisplayDevID dev_id,
                            const DisplayTextFrame *frame);
int display_dev_get_resolution(enum DisplayDevID dev_id,
                               uint16_t *width,
                               uint16_t *height);
int display_dev_draw_bitmap(enum DisplayDevID dev_id,
                            uint16_t x_start,
                            uint16_t y_start,
                            uint16_t x_end,
                            uint16_t y_end,
                            const uint16_t *rgb565_data);
int display_dev_submit_mono_region(enum DisplayDevID dev_id,
                                   uint16_t x_start,
                                   uint16_t y_start,
                                   uint16_t x_end,
                                   uint16_t y_end,
                                   const uint8_t *mono_bits,
                                   uint16_t mono_row_bytes,
                                   uint8_t bit1_is_white);
int display_dev_commit(enum DisplayDevID dev_id,
                       enum DisplayRefreshMode refresh_mode);

#ifdef __cplusplus
}
#endif
