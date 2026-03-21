#include <stddef.h>
#include <string.h>

#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_interface.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_lcd_panel_vendor.h"

#include "drv_i2c.h"

#include "display/i2c_text_display.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("disp_lcd")
#endif

enum
{
    ST7789_WIDTH = 320,
    ST7789_HEIGHT = 240,
    ST7789_LINE_CHUNK = 20,

    ST7789_SPI_HOST = SPI3_HOST,
    ST7789_SPI_SCLK_PIN = 12,
    ST7789_SPI_MOSI_PIN = 11,
    ST7789_SPI_MISO_PIN = 13,
    ST7789_SPI_DC_PIN = 40,
    ST7789_SPI_CS_PIN = 21,
    ST7789_SPI_PCLK_HZ = 40 * 1000 * 1000,

    XL9555_REG_OUTPUT_PORT0 = 2,
    XL9555_REG_CONFIG_PORT0 = 6,

    XL9555_OUTPUT_BEEP_DIS = 1 << 3,
    XL9555_OUTPUT_SPK_DIS = 1 << 2,
    XL9555_OUTPUT_LCD_BL = 1 << 8,
    XL9555_OUTPUT_SLCD_RST = 1 << 10,
    XL9555_OUTPUT_SLCD_PWR = 1 << 11,
};

struct DisplayState
{
    uint8_t initialized;
    uint8_t has_last_frame;
    DisplayTextFrame last_frame;

    esp_lcd_panel_io_handle_t io_handle;
    esp_lcd_panel_handle_t panel_handle;
};

static struct DisplayState g_display_state = {0};

static int i2cTextDisplayXL9555WriteReg16(const DisplayI2CAttribute_t *attr,
                                          const uint8_t dev_addr,
                                          const uint8_t reg,
                                          const uint16_t value)
{
    const uint8_t tx[3] = {
        reg,
        (uint8_t)(value & 0xFF),
        (uint8_t)((value >> 8) & 0xFF),
    };

    return device_i2c_write(attr,
                            dev_addr,
                            tx,
                            sizeof(tx));
}

static int i2cTextDisplayTryPowerOnByXL9555(const DisplayI2CAttribute_t *attr,
                                            const uint8_t dev_addr)
{
    const uint16_t out_high = XL9555_OUTPUT_BEEP_DIS
        | XL9555_OUTPUT_SPK_DIS
        | XL9555_OUTPUT_LCD_BL
        | XL9555_OUTPUT_SLCD_PWR
        | XL9555_OUTPUT_SLCD_RST;

    const uint16_t out_low_reset = out_high & (uint16_t)(~XL9555_OUTPUT_SLCD_RST);

    if (i2cTextDisplayXL9555WriteReg16(attr,
                                       dev_addr,
                                       XL9555_REG_CONFIG_PORT0,
                                       0xF003)
        != 0)
    {
        return 1;
    }

    if (i2cTextDisplayXL9555WriteReg16(attr,
                                       dev_addr,
                                       XL9555_REG_OUTPUT_PORT0,
                                       out_low_reset)
        != 0)
    {
        return 2;
    }

    platformDelayMs(20);

    if (i2cTextDisplayXL9555WriteReg16(attr,
                                       dev_addr,
                                       XL9555_REG_OUTPUT_PORT0,
                                       out_high)
        != 0)
    {
        return 3;
    }

    platformDelayMs(20);
    return 0;
}

static int i2cTextDisplayInitPanel(void)
{
    const spi_bus_config_t bus_cfg = {
        .sclk_io_num = ST7789_SPI_SCLK_PIN,
        .mosi_io_num = ST7789_SPI_MOSI_PIN,
        .miso_io_num = ST7789_SPI_MISO_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = ST7789_WIDTH * ST7789_LINE_CHUNK * (int)sizeof(uint16_t),
        .flags = 0,
        .isr_cpu_id = ESP_INTR_CPU_AFFINITY_AUTO,
        .intr_flags = 0,
    };

    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = ST7789_SPI_DC_PIN,
        .cs_gpio_num = ST7789_SPI_CS_PIN,
        .pclk_hz = ST7789_SPI_PCLK_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 10,
    };

    const esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = GPIO_NUM_NC,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .data_endian = LCD_RGB_DATA_ENDIAN_BIG,
    };

    esp_err_t err = spi_bus_initialize(ST7789_SPI_HOST,
                                       &bus_cfg,
                                       SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to init st7789 spi bus, err=0x%x.",
                      (unsigned int)err);
        return 1;
    }

    err = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)ST7789_SPI_HOST,
                                   &io_cfg,
                                   &g_display_state.io_handle);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to create st7789 io handle, err=0x%x.",
                      (unsigned int)err);
        return 2;
    }

    err = esp_lcd_new_panel_st7789(g_display_state.io_handle,
                                   &panel_cfg,
                                   &g_display_state.panel_handle);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to create st7789 panel handle, err=0x%x.",
                      (unsigned int)err);
        return 3;
    }

    if (esp_lcd_panel_reset(g_display_state.panel_handle) != ESP_OK
        || esp_lcd_panel_invert_color(g_display_state.panel_handle, true) != ESP_OK
        || esp_lcd_panel_init(g_display_state.panel_handle) != ESP_OK
        || esp_lcd_panel_disp_on_off(g_display_state.panel_handle, true) != ESP_OK
        || esp_lcd_panel_swap_xy(g_display_state.panel_handle, true) != ESP_OK
        || esp_lcd_panel_mirror(g_display_state.panel_handle, true, false) != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to initialize st7789 panel runtime.");
        return 4;
    }

    return 0;
}

static int i2cTextDisplayFillColor(const uint16_t color)
{
    uint16_t *line_buf;
    uint32_t index;
    int y_start;
    const uint16_t color_be = (uint16_t)(((color & 0x00FFu) << 8)
                                         | ((color & 0xFF00u) >> 8));

    if (g_display_state.panel_handle == NULL)
    {
        return 1;
    }

    line_buf = heap_caps_malloc(ST7789_WIDTH
                                * ST7789_LINE_CHUNK
                                * sizeof(uint16_t),
                                MALLOC_CAP_DMA);
    if (line_buf == NULL)
    {
        return 2;
    }

    for (index = 0; index < ST7789_WIDTH * ST7789_LINE_CHUNK; ++index)
    {
        line_buf[index] = color_be;
    }

    for (y_start = 0; y_start < ST7789_HEIGHT; y_start += ST7789_LINE_CHUNK)
    {
        int y_end = y_start + ST7789_LINE_CHUNK;
        if (y_end > ST7789_HEIGHT)
        {
            y_end = ST7789_HEIGHT;
        }

        if (esp_lcd_panel_draw_bitmap(g_display_state.panel_handle,
                                      0,
                                      y_start,
                                      ST7789_WIDTH,
                                      y_end,
                                      line_buf)
            != ESP_OK)
        {
            heap_caps_free(line_buf);
            return 3;
        }
    }

    heap_caps_free(line_buf);
    return 0;
}

int i2c_text_display_init(const DisplayI2CAttribute_t *attr,
                          const uint8_t dev_addr)
{
    int init_ret;
    int panel_ret;

    if (attr == NULL)
    {
        return 1;
    }

    init_ret = device_i2c_init(attr);
    if (init_ret != 0 && init_ret != 2)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to init i2c bus for xl9555.");
        return 2;
    }

    if (i2cTextDisplayTryPowerOnByXL9555(attr, dev_addr) != 0)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "XL9555 power sequence failed, continue direct st7789 init.");
    }

    panel_ret = i2cTextDisplayInitPanel();
    if (panel_ret != 0)
    {
        return 3;
    }

    g_display_state.initialized = 1;
    g_display_state.has_last_frame = 0;

    PLATFORM_LOGI(LOG_TAG,
                  "ST7789 ready spi_host=%d sclk=IO%d mosi=IO%d dc=IO%d cs=IO%d.",
                  ST7789_SPI_HOST,
                  ST7789_SPI_SCLK_PIN,
                  ST7789_SPI_MOSI_PIN,
                  ST7789_SPI_DC_PIN,
                  ST7789_SPI_CS_PIN);

    return 0;
}

void i2c_text_display_deinit(const DisplayI2CAttribute_t *attr)
{
    if (g_display_state.panel_handle != NULL)
    {
        (void)esp_lcd_panel_disp_on_off(g_display_state.panel_handle, false);
        (void)esp_lcd_panel_del(g_display_state.panel_handle);
        g_display_state.panel_handle = NULL;
    }

    if (g_display_state.io_handle != NULL)
    {
        (void)esp_lcd_panel_io_del(g_display_state.io_handle);
        g_display_state.io_handle = NULL;
    }

    if (attr != NULL)
    {
        device_i2c_deinit(attr);
    }

    g_display_state.initialized = 0;
    g_display_state.has_last_frame = 0;
}

int i2c_text_display_clear(const DisplayI2CAttribute_t *attr,
                           const uint8_t dev_addr)
{
    (void)attr;
    (void)dev_addr;

    if (!g_display_state.initialized)
    {
        return 2;
    }

    if (i2cTextDisplayFillColor(0x0000) != 0)
    {
        return 3;
    }

    g_display_state.has_last_frame = 0;
    return 0;
}

int i2c_text_display_render_text(const DisplayI2CAttribute_t *attr,
                                 const uint8_t dev_addr,
                                 const DisplayTextFrame *frame)
{
    (void)attr;
    (void)dev_addr;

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
        if (i2cTextDisplayFillColor(0xFFFF) != 0)
        {
            return 3;
        }

        PLATFORM_LOGI(LOG_TAG, "ST7789 bring-up frame rendered.");
    }

    g_display_state.last_frame = *frame;
    g_display_state.has_last_frame = 1;
    return 0;
}

int i2c_text_display_get_resolution(uint16_t *width,
                                    uint16_t *height)
{
    if (width == NULL || height == NULL)
    {
        return 1;
    }

    *width = ST7789_WIDTH;
    *height = ST7789_HEIGHT;
    return 0;
}

int i2c_text_display_draw_bitmap(const DisplayI2CAttribute_t *attr,
                                 const uint8_t dev_addr,
                                 const uint16_t x_start,
                                 const uint16_t y_start,
                                 const uint16_t x_end,
                                 const uint16_t y_end,
                                 const uint16_t *rgb565_data)
{
    uint16_t *dma_line_buf;
    uint16_t row_index;
    uint32_t column_index;
    const uint32_t line_width = (uint32_t)(x_end - x_start);

    (void)attr;
    (void)dev_addr;

    if (rgb565_data == NULL)
    {
        return 1;
    }

    if (!g_display_state.initialized || g_display_state.panel_handle == NULL)
    {
        return 2;
    }

    if (x_start >= x_end || y_start >= y_end
        || x_end > ST7789_WIDTH || y_end > ST7789_HEIGHT)
    {
        return 3;
    }

    dma_line_buf = heap_caps_malloc(line_width * sizeof(uint16_t),
                                    MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (dma_line_buf == NULL)
    {
        return 4;
    }

    for (row_index = y_start; row_index < y_end; ++row_index)
    {
        const uint16_t *src_line = rgb565_data
            + (uint32_t)(row_index - y_start) * line_width;

        for (column_index = 0; column_index < line_width; ++column_index)
        {
            const uint16_t raw = src_line[column_index];
            dma_line_buf[column_index] = (uint16_t)(((raw & 0x00FFu) << 8)
                                                    | ((raw & 0xFF00u) >> 8));
        }

        if (esp_lcd_panel_draw_bitmap(g_display_state.panel_handle,
                                      x_start,
                                      row_index,
                                      x_end,
                                      (int)row_index + 1,
                                      dma_line_buf)
            != ESP_OK)
        {
            heap_caps_free(dma_line_buf);
            return 5;
        }
    }

    heap_caps_free(dma_line_buf);
    return 0;
}

int i2c_text_display_submit_mono_region(const DisplayI2CAttribute_t *attr,
                                        const uint8_t dev_addr,
                                        const uint16_t x_start,
                                        const uint16_t y_start,
                                        const uint16_t x_end,
                                        const uint16_t y_end,
                                        const uint8_t *mono_bits,
                                        const uint16_t mono_row_bytes,
                                        const uint8_t bit1_is_white)
{
    uint16_t *dma_line_buf;
    uint16_t row_index;
    uint32_t column_index;
    const uint16_t area_width = (uint16_t)(x_end - x_start);
    const uint16_t area_height = (uint16_t)(y_end - y_start);
    const uint16_t required_row_bytes = (uint16_t)((area_width + 7u) / 8u);

    (void)attr;
    (void)dev_addr;

    if (mono_bits == NULL || mono_row_bytes < required_row_bytes)
    {
        return 1;
    }

    if (!g_display_state.initialized || g_display_state.panel_handle == NULL)
    {
        return 2;
    }

    if (x_start >= x_end || y_start >= y_end
        || x_end > ST7789_WIDTH || y_end > ST7789_HEIGHT)
    {
        return 3;
    }

    dma_line_buf = heap_caps_malloc((size_t)area_width * sizeof(uint16_t),
                                    MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (dma_line_buf == NULL)
    {
        return 4;
    }

    for (row_index = 0; row_index < area_height; ++row_index)
    {
        const uint8_t *src_row = mono_bits + (size_t)row_index * mono_row_bytes;

        for (column_index = 0; column_index < area_width; ++column_index)
        {
            const uint8_t src_bit =
                (uint8_t)((src_row[column_index / 8u] >> (column_index % 8u)) & 0x1u);
            const uint8_t is_white = bit1_is_white ? src_bit : (uint8_t)(!src_bit);
            const uint16_t rgb565_raw = is_white ? 0xFFFF : 0x0000;

            dma_line_buf[column_index] = (uint16_t)(((rgb565_raw & 0x00FFu) << 8)
                                                    | ((rgb565_raw & 0xFF00u) >> 8));
        }

        if (esp_lcd_panel_draw_bitmap(g_display_state.panel_handle,
                                      x_start,
                                      (int)y_start + row_index,
                                      x_end,
                                      (int)y_start + row_index + 1,
                                      dma_line_buf)
            != ESP_OK)
        {
            heap_caps_free(dma_line_buf);
            return 5;
        }
    }

    heap_caps_free(dma_line_buf);
    return 0;
}

int i2c_text_display_commit(const enum DisplayRefreshMode refresh_mode)
{
    (void)refresh_mode;
    return 0;
}
