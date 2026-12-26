#include <stddef.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_interface.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_lcd_panel_vendor.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "display/st7789.h"
#include "input/xl9555.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("disp_lcd")
#endif

/* Installation orientation: edit only these three values to fit the panel
 * rotation. Swap selects landscape and its pixel coordinates; mirror axes are
 * in the logical (post-swap) frame. All combinations retain 320x240 landscape
 * and 240x320 portrait. The portrait default must be checked on the panel. */
#ifndef ST7789_SWAP_XY
#define ST7789_SWAP_XY false
#endif
#ifndef ST7789_MIRROR_X
#define ST7789_MIRROR_X false
#endif
#ifndef ST7789_MIRROR_Y
#define ST7789_MIRROR_Y false
#endif

enum
{
    /* Logical framebuffer dimensions for the portrait default above. */
    ST7789_WIDTH = 240,
    ST7789_HEIGHT = 320,
    ST7789_LINE_CHUNK = 20,

    ST7789_SPI_HOST = SPI3_HOST,
    ST7789_SPI_SCLK_PIN = 14,
    ST7789_SPI_MOSI_PIN = 48,
    /* New board is write-only: no panel MISO exists, GPIO_NUM_NC (-1) disables it. */
    ST7789_SPI_MISO_PIN = -1,
    ST7789_SPI_DC_PIN = 21,
    ST7789_SPI_CS_PIN = 47,
    ST7789_SPI_PCLK_HZ = 40 * 1000 * 1000,

    /* Old-board speaker/beep-disable outputs (P02/P03) are now KEY5/KEY2.
     *
     * WARNING: the schematic/doc net map (docs/plans/altium_helper/net_labels.txt
     * and docs/plans/2026-04-12-schematic-guide.md) is KNOWN WRONG about the
     * panel enable pins and must NOT be used as a pin source. The standing
     * firmware drives only the empirically-verified enables: legacy reset P0.6
     * and legacy panel power SLCD_PWR P1.3. P1.1/P1.2 are never driven by the
     * standing init. The backlight is the dedicated GPIO (display_cfg
     * bl_pwm_pin) driven by LEDC PWM below, not an expander bit. */
    XL9555_OUTPUT_SLCD_PWR = 1 << 11,  /* P1.3 panel power (legacy, verified) */

    XL9555_RESET_LOW_MS = 20,
    XL9555_RESET_SETTLE_MS = 20,

    /* Backlight PWM. The buzzer already owns LEDC timer 0 / channel 0, so use
     * timer 1 / channel 1 in low-speed mode. The channel is configured with
     * duty 0 and stays dark until the HMI has rendered its first full frame. */
    ST7789_BACKLIGHT_LEDC_TIMER = LEDC_TIMER_1,
    ST7789_BACKLIGHT_LEDC_CHANNEL = LEDC_CHANNEL_1,
    ST7789_BACKLIGHT_LEDC_FREQ_HZ = 5000,
    ST7789_BACKLIGHT_DUTY_RESOLUTION = LEDC_TIMER_8_BIT,
    ST7789_BACKLIGHT_DUTY_MAX = 255,

    /* Upper bound for one colour transaction to signal completion. A row at
     * 40 MHz takes well under 1 ms, so one second only trips on a real fault. */
    ST7789_DMA_WAIT_TIMEOUT_MS = 1000,
};

struct St7789State
{
    uint8_t initialized;
    uint8_t backlight_ready;
    uint8_t backlight_percent;
    uint8_t spi_bus_owned;
    uint8_t dma_ready;
    uint8_t dma_in_flight;
    uint8_t dma_fault;

    Xl9555Handle_t *xl9555;
    esp_lcd_panel_io_handle_t io_handle;
    esp_lcd_panel_handle_t panel_handle;
    SemaphoreHandle_t dma_done_sem;
    StaticSemaphore_t dma_done_storage;
};

static struct St7789State g_st7789_state = {0};

enum
{
    ST7789_DMA_OK = 0,
    ST7789_DMA_ERR_STATE,
    ST7789_DMA_ERR_QUEUE,
    ST7789_DMA_ERR_TIMEOUT,
};

/* Invoked from the SPI completion ISR when the final colour chunk of one
 * esp_lcd_panel_draw_bitmap() call has been transmitted. Only the statically
 * allocated binary semaphore is touched here: no allocation, no logging and
 * no panel/bus calls are made in ISR context. */
static bool IRAM_ATTR st7789ColorTransDoneCallback(
    esp_lcd_panel_io_handle_t panel_io,
    esp_lcd_panel_io_event_data_t *event_data,
    void *user_ctx)
{
    (void)panel_io;
    (void)event_data;
    struct St7789State *state = (struct St7789State *)user_ctx;
    BaseType_t higher_priority_task_woken = pdFALSE;

    if (state != NULL && state->dma_done_sem != NULL)
    {
        (void)xSemaphoreGiveFromISR(state->dma_done_sem,
                                    &higher_priority_task_woken);
    }

    return higher_priority_task_woken == pdTRUE;
}

/* True only while the DMA completion path is usable and no transfer is
 * outstanding. Callers check this before allocating a line buffer so a latched
 * fault cannot cause an unreferenced buffer leak on every retry. */
static bool st7789DmaCanSubmit(void)
{
    return g_st7789_state.dma_ready
        && g_st7789_state.dma_done_sem != NULL
        && !g_st7789_state.dma_fault
        && !g_st7789_state.dma_in_flight;
}

/* Queue one colour transfer and wait until on_color_trans_done fires.
 *
 * ESP-IDF's esp_lcd_panel_io_tx_color() only queues the colour buffer; the DMA
 * still reads it after esp_lcd_panel_draw_bitmap() returns. On ST7789_DMA_OK
 * the caller owns the buffer again. On timeout or enqueue failure the buffer
 * must NOT be freed/reused because DMA may still reference it; the DMA path is
 * latched as faulted and no further transfer is accepted until deinit. */
static int st7789SubmitColorAndWait(const uint16_t x_start,
                                    const uint16_t y_start,
                                    const uint16_t x_end,
                                    const uint16_t y_end,
                                    const uint16_t *pixels)
{
    struct St7789State *state = &g_st7789_state;

    if (!st7789DmaCanSubmit())
    {
        return ST7789_DMA_ERR_STATE;
    }

    /* Drain any stale completion before arming this transaction so a late
     * signal can never be mistaken for the completion of this row/chunk. */
    while (xSemaphoreTake(state->dma_done_sem, 0) == pdTRUE)
    {
    }

    const esp_err_t err = esp_lcd_panel_draw_bitmap(state->panel_handle,
                                                    x_start,
                                                    y_start,
                                                    x_end,
                                                    y_end,
                                                    pixels);
    if (err != ESP_OK)
    {
        /* tx_color can fail after some chunks were queued; keep the buffer and
         * stop using this panel path rather than risking a DMA use-after-free. */
        state->dma_fault = 1;
        state->dma_in_flight = 1;
        PLATFORM_LOGE(LOG_TAG,
                      "ST7789 draw enqueue failed: x=%u..%u y=%u..%u err=0x%x; DMA path disabled.",
                      (unsigned int)x_start,
                      (unsigned int)x_end,
                      (unsigned int)y_start,
                      (unsigned int)y_end,
                      (unsigned int)err);
        return ST7789_DMA_ERR_QUEUE;
    }

    state->dma_in_flight = 1;
    if (xSemaphoreTake(state->dma_done_sem,
                       pdMS_TO_TICKS(ST7789_DMA_WAIT_TIMEOUT_MS))
        != pdTRUE)
    {
        state->dma_fault = 1;
        PLATFORM_LOGE(LOG_TAG,
                      "ST7789 DMA completion timeout after %u ms: x=%u..%u y=%u..%u; line buffer retained, further transfers disabled until deinit.",
                      (unsigned int)ST7789_DMA_WAIT_TIMEOUT_MS,
                      (unsigned int)x_start,
                      (unsigned int)x_end,
                      (unsigned int)y_start,
                      (unsigned int)y_end);
        return ST7789_DMA_ERR_TIMEOUT;
    }

    state->dma_in_flight = 0;
    return ST7789_DMA_OK;
}

/* Configure the display-owned XL9555 direction bits as outputs through the
 * layer. The key-input driver shares port-0 (P00..P03/P05 are its active-low
 * inputs, P04 is grounded), so the conflict check plus the layer's reserved-mask guard keep its
 * direction word intact on every board. */
static int st7789Xl9555ConfigurePins(
    Xl9555Handle_t *xl9555,
    const DisplayXl9555Attribute_t *xl9555_attr)
{
    const uint16_t owned_port0 = (uint16_t)(xl9555_attr->lcd_reset_mask & 0x00FFu);
    const uint16_t input_port0 = (uint16_t)(xl9555_attr->port0_config & 0x00FFu);
    /* Display-owned output bits: LCD reset P0.6 and SLCD_PWR=P1.3, plus
     * P1.1/P1.2 held as outputs for direction parity but never driven. P1.0 is
     * not display-owned (the backlight is the dedicated LEDC PWM GPIO) and
     * P1.4..P1.7 stay inputs here. */
    const uint16_t owned_mask =
        (uint16_t)(owned_port0 | (uint16_t)(0x0Eu << 8));

    /* The display-owned direction bits must never overlap a key-input pin, or
     * the read-modify-write would silently rewrite a key's direction. */
    if ((owned_port0 & input_port0) != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "XL9555 port0 direction conflict: display=0x%02x inputs=0x%02x.",
                      (unsigned int)owned_port0,
                      (unsigned int)input_port0);
        return 3;
    }

    if (xl9555_configure_output(xl9555, owned_mask) != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "XL9555 config RMW failed: owned_mask=0x%04x (LCD reset P06=out, key bits preserved).",
                      (unsigned int)owned_mask);
        return 1;
    }

    return 0;
}

/* Explicit, observable bring-up of the XL9555-owned panel enables: configure
 * directions, assert panel power, then pulse reset. Every step is attempted and
 * logged independently so an unrelated failure cannot mask the next one.
 * Returns 0 on success or the FIRST failing XL9555 step code. The backlight is
 * deliberately NOT touched here: it is a dedicated LEDC PWM channel that is
 * configured separately with duty 0 and only lit by the HMI backlight manager
 * after the first complete frame. */
static int st7789PowerSequence(Xl9555Handle_t *xl9555)
{
    const DisplayXl9555Attribute_t *xl9555_attr =
        get_display_xl9555_attr_by_id(DISPLAY_XL9555_ATTR_ID_DEFAULT);
    const uint16_t reset_mask = xl9555_attr->lcd_reset_mask;
    /* Only the legacy P0.6 reset is pulsed (the doc P1.1 reset is NOT used); it
     * is released HIGH and held there for the rest of the run. */
    const uint16_t reset_pulse_mask = reset_mask;
    int first_error = 0;
    int step_ret;

    step_ret = st7789Xl9555ConfigurePins(xl9555, xl9555_attr);
    if (step_ret != 0)
    {
        first_error = 10 + step_ret;
    }
    else
    {
        PLATFORM_LOGI(LOG_TAG, "XL9555 config RMW step ok.");
    }

    /* Panel power: assert ONLY the legacy P1.3 (SLCD_PWR) and keep it asserted
     * for the rest of the run. The doc P1.2 power bit is NOT driven. */
    step_ret = xl9555_write(xl9555, XL9555_OUTPUT_SLCD_PWR, 0);
    if (step_ret != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "XL9555 power step failed: SLCD_PWR P1.3 bit=0x%04x ret=%d.",
                      (unsigned int)XL9555_OUTPUT_SLCD_PWR,
                      step_ret);
        if (first_error == 0)
        {
            first_error = 20;
        }
    }
    else
    {
        PLATFORM_LOGI(LOG_TAG,
                      "XL9555 power step ok: SLCD_PWR P1.3 bit=0x%04x.",
                      (unsigned int)XL9555_OUTPUT_SLCD_PWR);
    }
    step_ret = xl9555_write(xl9555, 0, reset_pulse_mask);
    if (step_ret != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "XL9555 reset step failed: P06 low bit=0x%04x ret=%d.",
                      (unsigned int)reset_pulse_mask,
                      step_ret);
        if (first_error == 0)
        {
            first_error = 30;
        }
    }
    else
    {
        PLATFORM_LOGI(LOG_TAG,
                      "XL9555 reset step ok: P06 low bit=0x%04x.",
                      (unsigned int)reset_pulse_mask);
    }
    platformDelayMs(XL9555_RESET_LOW_MS);

    step_ret =
        xl9555_write(xl9555, reset_pulse_mask, 0);
    if (step_ret != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "XL9555 reset step failed: P06 high bit=0x%04x ret=%d.",
                      (unsigned int)reset_pulse_mask,
                      step_ret);
        if (first_error == 0)
        {
            first_error = 31;
        }
    }
    else
    {
        PLATFORM_LOGI(LOG_TAG,
                      "XL9555 reset step ok: P06 high bit=0x%04x.",
                      (unsigned int)reset_pulse_mask);
    }
    platformDelayMs(XL9555_RESET_SETTLE_MS);

    /* The doc net map (see the pin-source WARNING above) is also WRONG about the
     * BL_PWM net: GPIO12 is NOT a free backlight pin here. This firmware already
     * owns GPIO12 as the XL9555 I2C SDA (display_cfg.c and input/default.c,
     * DEVICE_I2C_PORT_0 -- the very bus the expander ACKs on), so GPIO12 is left
     * to the I2C driver and never driven as a backlight output. The real
     * backlight is get_display_lcd_bl_pwm_pin() (GPIO45 on this board), driven
     * by the LEDC channel initialized in st7789BacklightInit(). */

    return first_error;
}

static uint32_t st7789BacklightDutyFromPercent(const uint8_t percent)
{
    const uint32_t clamped = percent > 100u ? 100u : (uint32_t)percent;
    return (clamped * (uint32_t)ST7789_BACKLIGHT_DUTY_MAX + 50u) / 100u;
}

/* Configure LEDC timer 1 / channel 1 for the dedicated backlight pin with duty
 * 0. The pin is actively held low by the PWM channel from here on; nothing in
 * the panel/power path drives it with gpio_set_level(). Returns 0 when the PWM
 * is ready (or when the board has no backlight pin configured). */
static int st7789BacklightInit(void)
{
    const int pin = get_display_lcd_bl_pwm_pin();
    ledc_timer_config_t timer_config = {0};
    ledc_channel_config_t channel_config = {0};
    esp_err_t err;

    if (g_st7789_state.backlight_ready)
    {
        return 0;
    }

    g_st7789_state.backlight_percent = 0;
    if (pin < 0)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "No backlight PWM pin configured (bl_pwm_pin=%d); backlight stays off.",
                      pin);
        return 0;
    }

    timer_config.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_config.duty_resolution = (ledc_timer_bit_t)ST7789_BACKLIGHT_DUTY_RESOLUTION;
    timer_config.timer_num = (ledc_timer_t)ST7789_BACKLIGHT_LEDC_TIMER;
    timer_config.freq_hz = ST7789_BACKLIGHT_LEDC_FREQ_HZ;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    timer_config.deconfigure = false;
    err = ledc_timer_config(&timer_config);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Backlight LEDC timer config failed (timer=%d), err=0x%x.",
                      (int)ST7789_BACKLIGHT_LEDC_TIMER,
                      (unsigned int)err);
        return 1;
    }

    channel_config.gpio_num = pin;
    channel_config.speed_mode = LEDC_LOW_SPEED_MODE;
    channel_config.channel = (ledc_channel_t)ST7789_BACKLIGHT_LEDC_CHANNEL;
    channel_config.timer_sel = (ledc_timer_t)ST7789_BACKLIGHT_LEDC_TIMER;
    channel_config.duty = 0;
    channel_config.hpoint = 0;
    channel_config.sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD;
    channel_config.flags.output_invert = 0;
    err = ledc_channel_config(&channel_config);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Backlight LEDC channel config failed (pin=IO%d channel=%d), err=0x%x.",
                      pin,
                      (int)ST7789_BACKLIGHT_LEDC_CHANNEL,
                      (unsigned int)err);

        /* Release the timer we just configured so a retry can start clean. */
        (void)ledc_timer_pause(LEDC_LOW_SPEED_MODE,
                               (ledc_timer_t)ST7789_BACKLIGHT_LEDC_TIMER);
        timer_config.freq_hz = 0;
        timer_config.deconfigure = true;
        (void)ledc_timer_config(&timer_config);
        return 2;
    }

    g_st7789_state.backlight_ready = 1;
    g_st7789_state.backlight_percent = 0;
    PLATFORM_LOGI(LOG_TAG,
                  "Backlight PWM ready: pin=IO%d timer=%d channel=%d freq=%d Hz, duty=0%% until first HMI frame.",
                  pin,
                  (int)ST7789_BACKLIGHT_LEDC_TIMER,
                  (int)ST7789_BACKLIGHT_LEDC_CHANNEL,
                  (int)ST7789_BACKLIGHT_LEDC_FREQ_HZ);
    return 0;
}

/* Drive the backlight low, stop the channel and release the LEDC timer. */
static void st7789BacklightDeinit(void)
{
    ledc_timer_config_t timer_config = {0};
    esp_err_t err;

    if (!g_st7789_state.backlight_ready)
    {
        g_st7789_state.backlight_percent = 0;
        return;
    }

    err = ledc_set_duty(LEDC_LOW_SPEED_MODE,
                        (ledc_channel_t)ST7789_BACKLIGHT_LEDC_CHANNEL,
                        0);
    if (err == ESP_OK)
    {
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE,
                               (ledc_channel_t)ST7789_BACKLIGHT_LEDC_CHANNEL);
    }
    if (err == ESP_OK)
    {
        err = ledc_stop(LEDC_LOW_SPEED_MODE,
                        (ledc_channel_t)ST7789_BACKLIGHT_LEDC_CHANNEL,
                        0);
    }
    if (err != ESP_OK)
    {
        PLATFORM_LOGW(LOG_TAG, "Failed to turn off backlight channel, err=0x%x.",
                      (unsigned int)err);
    }

    err = ledc_timer_pause(LEDC_LOW_SPEED_MODE,
                           (ledc_timer_t)ST7789_BACKLIGHT_LEDC_TIMER);
    if (err != ESP_OK)
    {
        PLATFORM_LOGW(LOG_TAG, "Failed to pause backlight LEDC timer, err=0x%x.",
                      (unsigned int)err);
    }

    timer_config.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_config.duty_resolution = (ledc_timer_bit_t)ST7789_BACKLIGHT_DUTY_RESOLUTION;
    timer_config.timer_num = (ledc_timer_t)ST7789_BACKLIGHT_LEDC_TIMER;
    timer_config.freq_hz = 0;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    timer_config.deconfigure = true;
    err = ledc_timer_config(&timer_config);
    if (err != ESP_OK)
    {
        PLATFORM_LOGW(LOG_TAG, "Failed to release backlight LEDC timer, err=0x%x.",
                      (unsigned int)err);
    }

    g_st7789_state.backlight_ready = 0;
    g_st7789_state.backlight_percent = 0;
}

static int st7789PanelRuntimeStart(void)
{
    if (g_st7789_state.panel_handle == NULL || !st7789DmaCanSubmit())
    {
        return 1;
    }

    if (esp_lcd_panel_reset(g_st7789_state.panel_handle) != ESP_OK
        || esp_lcd_panel_init(g_st7789_state.panel_handle) != ESP_OK
        /* The UI sends paper white as 0xFFFF and ink black as 0x0000.  Keep
         * panel inversion off so those values appear as a white background
         * with black ink instead of a negative (black-based) image. */
        || esp_lcd_panel_invert_color(g_st7789_state.panel_handle, false) != ESP_OK
        || esp_lcd_panel_disp_on_off(g_st7789_state.panel_handle, true) != ESP_OK
        || esp_lcd_panel_swap_xy(g_st7789_state.panel_handle, ST7789_SWAP_XY) != ESP_OK
        || esp_lcd_panel_mirror(g_st7789_state.panel_handle, ST7789_MIRROR_X, ST7789_MIRROR_Y) != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to initialize st7789 panel runtime.");
        return 2;
    }

    return 0;
}

static int st7789InitPanel(void)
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
    if (err == ESP_OK)
    {
        g_st7789_state.spi_bus_owned = 1;
    }
    else if (err != ESP_ERR_INVALID_STATE)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to init st7789 spi bus, err=0x%x.",
                      (unsigned int)err);
        return 1;
    }
    /* ESP_ERR_INVALID_STATE means another owner already initialized this bus.
     * Keep spi_bus_owned clear so deinit never frees a bus we do not own. */

    err = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)ST7789_SPI_HOST,
                                   &io_cfg,
                                   &g_st7789_state.io_handle);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to create st7789 io handle, err=0x%x.",
                      (unsigned int)err);
        return 2;
    }

    /* The SPI panel IO queues colour transfers asynchronously. Register a
     * completion callback backed by a statically allocated binary semaphore
     * before any drawing can happen. */
    g_st7789_state.dma_done_sem =
        xSemaphoreCreateBinaryStatic(&g_st7789_state.dma_done_storage);
    if (g_st7789_state.dma_done_sem == NULL)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to create static ST7789 DMA completion semaphore.");
        return 5;
    }
    g_st7789_state.dma_in_flight = 0;
    g_st7789_state.dma_fault = 0;
    const esp_lcd_panel_io_callbacks_t io_callbacks = {
        .on_color_trans_done = st7789ColorTransDoneCallback,
    };
    err = esp_lcd_panel_io_register_event_callbacks(g_st7789_state.io_handle,
                                                    &io_callbacks,
                                                    &g_st7789_state);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to register ST7789 DMA completion callback, err=0x%x.",
                      (unsigned int)err);
        g_st7789_state.dma_done_sem = NULL;
        return 6;
    }
    g_st7789_state.dma_ready = 1;

    err = esp_lcd_new_panel_st7789(g_st7789_state.io_handle,
                                   &panel_cfg,
                                   &g_st7789_state.panel_handle);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to create st7789 panel handle, err=0x%x.",
                      (unsigned int)err);
        return 3;
    }

    if (st7789PanelRuntimeStart() != 0)
    {
        return 4;
    }

    return 0;
}

static int st7789FillColor(const uint16_t color)
{
    uint16_t *line_buf;
    uint32_t index;
    int y_start;
    const uint16_t color_be = (uint16_t)(((color & 0x00FFu) << 8)
                                         | ((color & 0xFF00u) >> 8));

    if (g_st7789_state.panel_handle == NULL)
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

        const int submit_ret = st7789SubmitColorAndWait(
            0,
            (uint16_t)y_start,
            ST7789_WIDTH,
            (uint16_t)y_end,
            line_buf);
        if (submit_ret != ST7789_DMA_OK)
        {
            /* The line buffer is intentionally retained: after a timeout DMA
             * may still read it. A queue failure also latches the DMA path. */
            if (submit_ret == ST7789_DMA_ERR_STATE)
            {
                heap_caps_free(line_buf);
                return 1;
            }
            return 6;
        }
    }

    heap_caps_free(line_buf);
    return 0;
}

int st7789_panel_init(const DisplayI2CAttribute_t *attr,
                      const uint8_t dev_addr)
{
    int init_ret;
    int backlight_ret;
    int panel_ret;
    int power_ret;

    if (attr == NULL)
    {
        return 1;
    }

    /* A deferred deinit deliberately leaves the panel/IO handles and DMA
     * bookkeeping alive. Do not open XL9555, overwrite handles or recreate the
     * completion semaphore in that state: a late completion token from the old
     * session could otherwise be consumed by a new session. Only a hardware
     * reset clears this condition. */
    if (g_st7789_state.dma_fault || g_st7789_state.dma_in_flight
        || g_st7789_state.io_handle != NULL
        || g_st7789_state.panel_handle != NULL)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "ST7789 init refused: prior DMA transaction unresolved; re-init refused until hardware reset (fault=%u in_flight=%u io=%p panel=%p).",
                      (unsigned int)g_st7789_state.dma_fault,
                      (unsigned int)g_st7789_state.dma_in_flight,
                      (void *)g_st7789_state.io_handle,
                      (void *)g_st7789_state.panel_handle);
        return 5;
    }

    init_ret = xl9555_open(attr, dev_addr, &g_st7789_state.xl9555);
    if (init_ret != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to open xl9555 expander.");
        return 2;
    }

    power_ret = st7789PowerSequence(g_st7789_state.xl9555);
    if (power_ret != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "XL9555 power sequence failed, code=%d, continue direct st7789 init.",
                      power_ret);
    }

    /* Configure the backlight PWM with duty 0 before the panel is initialized.
     * It stays dark until the HMI backlight manager activates after the first
     * complete frame. */
    backlight_ret = st7789BacklightInit();
    if (backlight_ret != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "ST7789 backlight PWM init failed, code=%d.",
                      backlight_ret);
        st7789_panel_deinit();
        return 4;
    }

    panel_ret = st7789InitPanel();
    if (panel_ret != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "ST7789 panel init failed, code=%d.",
                      panel_ret);
        st7789_panel_deinit();
        return 3;
    }

    g_st7789_state.initialized = 1;

    PLATFORM_LOGI(LOG_TAG,
                  "ST7789 ready spi_host=%d sclk=IO%d mosi=IO%d dc=IO%d cs=IO%d.",
                  ST7789_SPI_HOST,
                  ST7789_SPI_SCLK_PIN,
                  ST7789_SPI_MOSI_PIN,
                  ST7789_SPI_DC_PIN,
                  ST7789_SPI_CS_PIN);

    return 0;
}

void st7789_panel_deinit(void)
{
    /* Darken first so the shutdown sequence cannot flash the panel. */
    st7789BacklightDeinit();

    /* Normal draws already waited for every row/chunk. If a timeout or enqueue
     * failure latched the fault, give the pending transaction one final bounded
     * wait. If it is still not confirmed complete, keep the panel/IO/SPI
     * handles alive (leak) instead of freeing memory that DMA may still read. */
    if (g_st7789_state.dma_done_sem != NULL && g_st7789_state.dma_in_flight)
    {
        if (xSemaphoreTake(g_st7789_state.dma_done_sem,
                           pdMS_TO_TICKS(ST7789_DMA_WAIT_TIMEOUT_MS))
            == pdTRUE)
        {
            g_st7789_state.dma_in_flight = 0;
        }
        else
        {
            g_st7789_state.initialized = 0;
            PLATFORM_LOGE(LOG_TAG,
                          "ST7789 deinit deferred: DMA transaction still not complete; panel/io/SPI handles kept alive.");
            return;
        }
    }

    if (g_st7789_state.panel_handle != NULL)
    {
        (void)esp_lcd_panel_disp_on_off(g_st7789_state.panel_handle, false);
        (void)esp_lcd_panel_del(g_st7789_state.panel_handle);
        g_st7789_state.panel_handle = NULL;
    }

    if (g_st7789_state.io_handle != NULL)
    {
        (void)esp_lcd_panel_io_del(g_st7789_state.io_handle);
        g_st7789_state.io_handle = NULL;
    }

    /* No transaction is in flight at this point and the IO handle is gone, so
     * the static completion semaphore can be recreated by a later init. */
    g_st7789_state.dma_done_sem = NULL;
    g_st7789_state.dma_ready = 0;
    g_st7789_state.dma_in_flight = 0;
    g_st7789_state.dma_fault = 0;

    xl9555_close(g_st7789_state.xl9555);
    g_st7789_state.xl9555 = NULL;

    if (g_st7789_state.spi_bus_owned)
    {
        const esp_err_t free_err = spi_bus_free(ST7789_SPI_HOST);
        if (free_err != ESP_OK)
        {
            PLATFORM_LOGW(LOG_TAG,
                          "Failed to free ST7789 SPI bus, err=0x%x.",
                          (unsigned int)free_err);
        }
        g_st7789_state.spi_bus_owned = 0;
    }

    g_st7789_state.initialized = 0;
}

int st7789_panel_set_backlight(const uint8_t percent)
{
    const uint8_t clamped = percent > 100u ? 100u : percent;
    const uint32_t duty = st7789BacklightDutyFromPercent(clamped);
    esp_err_t err;

    if (!g_st7789_state.initialized)
    {
        return 2;
    }

    /* Boards without a backlight pin simply accept the request as a no-op. */
    if (!g_st7789_state.backlight_ready)
    {
        return 0;
    }

    if (g_st7789_state.backlight_percent == clamped)
    {
        return 0;
    }

    err = ledc_set_duty(LEDC_LOW_SPEED_MODE,
                        (ledc_channel_t)ST7789_BACKLIGHT_LEDC_CHANNEL,
                        duty);
    if (err == ESP_OK)
    {
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE,
                               (ledc_channel_t)ST7789_BACKLIGHT_LEDC_CHANNEL);
    }
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Backlight duty update failed: percent=%u duty=%u err=0x%x.",
                      (unsigned int)clamped,
                      (unsigned int)duty,
                      (unsigned int)err);
        return 3;
    }

    g_st7789_state.backlight_percent = clamped;
    return 0;
}

int st7789_panel_fill(const uint16_t rgb565_color)
{
    return st7789FillColor(rgb565_color);
}

int st7789_panel_get_resolution(uint16_t *width, uint16_t *height)
{
    if (width == NULL || height == NULL)
    {
        return 1;
    }

    *width = ST7789_WIDTH;
    *height = ST7789_HEIGHT;
    return 0;
}

int st7789_panel_draw_bitmap(const uint16_t x_start,
                             const uint16_t y_start,
                             const uint16_t x_end,
                             const uint16_t y_end,
                             const uint16_t *rgb565_data)
{
    uint16_t *dma_line_buf;
    uint16_t row_index;
    uint32_t column_index;
    const uint32_t line_width = (uint32_t)(x_end - x_start);

    if (rgb565_data == NULL)
    {
        return 1;
    }

    if (!g_st7789_state.initialized || g_st7789_state.panel_handle == NULL)
    {
        return 2;
    }

    if (x_start >= x_end || y_start >= y_end
        || x_end > ST7789_WIDTH || y_end > ST7789_HEIGHT)
    {
        return 3;
    }

    if (!st7789DmaCanSubmit())
    {
        return 6;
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

        const int submit_ret = st7789SubmitColorAndWait(
            x_start,
            row_index,
            x_end,
            (uint16_t)((int)row_index + 1),
            dma_line_buf);
        if (submit_ret != ST7789_DMA_OK)
        {
            if (submit_ret == ST7789_DMA_ERR_STATE)
            {
                heap_caps_free(dma_line_buf);
                return 5;
            }
            /* Do not free: DMA may still be reading this row's buffer. */
            return 6;
        }
    }

    heap_caps_free(dma_line_buf);
    return 0;
}

int st7789_panel_submit_mono_region(const uint16_t x_start,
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

    if (mono_bits == NULL || mono_row_bytes < required_row_bytes)
    {
        return 1;
    }

    if (!g_st7789_state.initialized || g_st7789_state.panel_handle == NULL)
    {
        return 2;
    }

    if (x_start >= x_end || y_start >= y_end
        || x_end > ST7789_WIDTH || y_end > ST7789_HEIGHT)
    {
        return 3;
    }

    if (!st7789DmaCanSubmit())
    {
        return 6;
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

        const int submit_ret = st7789SubmitColorAndWait(
            x_start,
            (uint16_t)((int)y_start + row_index),
            x_end,
            (uint16_t)((int)y_start + row_index + 1),
            dma_line_buf);
        if (submit_ret != ST7789_DMA_OK)
        {
            if (submit_ret == ST7789_DMA_ERR_STATE)
            {
                heap_caps_free(dma_line_buf);
                return 5;
            }
            /* Do not free: DMA may still be reading this row's buffer. */
            return 6;
        }
    }

    heap_caps_free(dma_line_buf);
    return 0;
}
