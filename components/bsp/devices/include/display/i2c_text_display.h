#pragma once

#include <stdint.h>

#include "display.h"
#include "display/display_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

int i2c_text_display_init(const DisplayI2CAttribute_t *attr,
                          uint8_t dev_addr);
void i2c_text_display_deinit(const DisplayI2CAttribute_t *attr);
int i2c_text_display_clear(const DisplayI2CAttribute_t *attr,
                           uint8_t dev_addr);
int i2c_text_display_render_text(const DisplayI2CAttribute_t *attr,
                                 uint8_t dev_addr,
                                 const DisplayTextFrame *frame);
int i2c_text_display_get_resolution(uint16_t *width,
                                    uint16_t *height);
int i2c_text_display_draw_bitmap(const DisplayI2CAttribute_t *attr,
                                 uint8_t dev_addr,
                                 uint16_t x_start,
                                 uint16_t y_start,
                                 uint16_t x_end,
                                 uint16_t y_end,
                                 const uint16_t *rgb565_data);
int i2c_text_display_submit_mono_region(const DisplayI2CAttribute_t *attr,
                                        uint8_t dev_addr,
                                        uint16_t x_start,
                                        uint16_t y_start,
                                        uint16_t x_end,
                                        uint16_t y_end,
                                        const uint8_t *mono_bits,
                                        uint16_t mono_row_bytes,
                                        uint8_t bit1_is_white);
int i2c_text_display_commit(enum DisplayRefreshMode refresh_mode);

#ifdef __cplusplus
}
#endif
