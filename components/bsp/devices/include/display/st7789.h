#pragma once

#include <stdint.h>

#include "display/display_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ===========================================================================
 * ST7789 panel application driver.
 *
 * Owns the whole ST7789 SPI panel path: the shared XL9555 reference used for
 * the panel power/reset sequence (reached only through the input/xl9555.h
 * pin-access API), the dedicated backlight PWM (LEDC timer 1 / channel 1),
 * the SPI/esp_lcd panel handles, the panel runtime init, the full-panel fill
 * and the RGB565 / 1bpp blit primitives. The display module keeps the LVGL
 * text-frame handover and calls into this driver; it never touches the panel
 * or the expander directly.
 * =========================================================================== */

/* Bring up the panel end to end: open the shared XL9555, run the panel
 * power/reset/backlight sequence, then create the SPI + esp_lcd panel handles
 * and run the panel runtime init. Returns 0 on success, 1 on a null attribute,
 * 2 when the expander cannot be opened, or 3 when the panel init fails. A
 * power-sequence failure is logged but does not abort the direct panel init. */
int st7789_panel_init(const DisplayI2CAttribute_t *attr, uint8_t dev_addr);

/* Tear down the panel handles and release the XL9555 reference. */
void st7789_panel_deinit(void);

/* Backlight PWM duty: 0 is fully dark, 100 is the panel maximum; values above
 * 100 are clamped. Returns 0 on success, 2 when the panel is not initialized,
 * 3 when the LEDC duty update fails. */
int st7789_panel_set_backlight(uint8_t percent);

/* Fill the whole panel with one RGB565 color. Returns 0 on success. */
int st7789_panel_fill(uint16_t rgb565_color);

/* Blit an RGB565 region (host byte order; the driver byte-swaps per row). */
int st7789_panel_draw_bitmap(uint16_t x_start,
                             uint16_t y_start,
                             uint16_t x_end,
                             uint16_t y_end,
                             const uint16_t *rgb565_data);

/* Blit a 1bpp region expanded to black/white RGB565. */
int st7789_panel_submit_mono_region(uint16_t x_start,
                                    uint16_t y_start,
                                    uint16_t x_end,
                                    uint16_t y_end,
                                    const uint8_t *mono_bits,
                                    uint16_t mono_row_bytes,
                                    uint8_t bit1_is_white);

/* Native panel resolution. Returns 0 on success, 1 on a null out-param. */
int st7789_panel_get_resolution(uint16_t *width, uint16_t *height);

#ifdef __cplusplus
}
#endif
