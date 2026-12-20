#include <stddef.h>

#include "driver/gpio.h"

#include "drv_i2c_sw.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("drv_i2c_sw")
#endif

enum
{
    DRV_I2C_SW_HALF_PERIOD_MIN_US = 1,
    DRV_I2C_SW_DEFAULT_TIMEOUT_MS = 50,
    DRV_I2C_SW_SCL_STRETCH_TIMEOUT_MS = 10,
    DRV_I2C_SW_ACK = 0,
    DRV_I2C_SW_NACK = 1,
    DRV_I2C_SW_TIMEOUT = 2,
};

struct SwI2CBusState
{
    uint8_t initialized;
    int sda_pin;
    int scl_pin;
    uint32_t half_period_us;
};

static struct SwI2CBusState g_sw_i2c_bus = {0};

/* -------------------------------------------------------------------------
 * Low-level line helpers.
 *
 * Both lines are open-drain (GPIO_MODE_INPUT_OUTPUT_OD): a 0 drives the line
 * low, a 1 releases it so the pull-up brings it high. Reading a line while
 * released returns the actual bus level.
 * ------------------------------------------------------------------------- */

static void drvI2cSwSdaLow(void)
{
    (void)gpio_set_level((gpio_num_t)g_sw_i2c_bus.sda_pin, 0);
}

static void drvI2cSwSdaRelease(void)
{
    (void)gpio_set_level((gpio_num_t)g_sw_i2c_bus.sda_pin, 1);
}

static void drvI2cSwSclLow(void)
{
    (void)gpio_set_level((gpio_num_t)g_sw_i2c_bus.scl_pin, 0);
}

static void drvI2cSwSclRelease(void)
{
    (void)gpio_set_level((gpio_num_t)g_sw_i2c_bus.scl_pin, 1);
}

static int drvI2cSwSdaRead(void)
{
    return gpio_get_level((gpio_num_t)g_sw_i2c_bus.sda_pin);
}

static int drvI2cSwSclRead(void)
{
    return gpio_get_level((gpio_num_t)g_sw_i2c_bus.scl_pin);
}

/* Busy-wait for at least delay_us. platformTimeNowUs() is microsecond
 * resolved, which is the granularity the bit-bang clock is built on. */
static void drvI2cSwDelayUs(const uint32_t delay_us)
{
    const int64_t start_us = platformTimeNowUs();

    while ((platformTimeNowUs() - start_us) < (int64_t)delay_us)
    {
    }
}

static void drvI2cSwDelayHalfPeriod(void)
{
    drvI2cSwDelayUs(g_sw_i2c_bus.half_period_us);
}

/* -------------------------------------------------------------------------
 * Frame-level primitives.
 * ------------------------------------------------------------------------- */

/* Wait for the slave to release SCL (clock stretching) with a bounded
 * timeout so a stuck bus cannot hang the caller forever. */
static int drvI2cSwWaitSclHigh(const uint32_t timeout_ms)
{
    const int64_t deadline_us = platformTimeNowUs()
        + (int64_t)timeout_ms * 1000;

    while (drvI2cSwSclRead() == 0)
    {
        if (platformTimeNowUs() >= deadline_us)
        {
            return DRV_I2C_SW_TIMEOUT;
        }
    }

    return DRV_I2C_SW_ACK;
}

static int drvI2cSwStartCondition(const uint32_t timeout_ms)
{
    drvI2cSwSdaRelease();
    drvI2cSwSclRelease();

    if (drvI2cSwWaitSclHigh(timeout_ms) != DRV_I2C_SW_ACK)
    {
        return DRV_I2C_SW_TIMEOUT;
    }

    drvI2cSwDelayHalfPeriod();
    drvI2cSwSdaLow();
    drvI2cSwDelayHalfPeriod();
    drvI2cSwSclLow();
    drvI2cSwDelayHalfPeriod();
    return DRV_I2C_SW_ACK;
}

static void drvI2cSwStopCondition(void)
{
    drvI2cSwSdaLow();
    drvI2cSwDelayHalfPeriod();
    drvI2cSwSclRelease();
    (void)drvI2cSwWaitSclHigh(DRV_I2C_SW_SCL_STRETCH_TIMEOUT_MS);
    drvI2cSwDelayHalfPeriod();
    drvI2cSwSdaRelease();
    drvI2cSwDelayHalfPeriod();
}

/* Send one byte MSB first, then sample the ACK bit. Returns ACK/NACK/... */
static int drvI2cSwSendByte(const uint8_t value, const uint32_t timeout_ms)
{
    int bit;
    int ack;

    for (bit = 7; bit >= 0; --bit)
    {
        if (((value >> bit) & 1U) != 0U)
        {
            drvI2cSwSdaRelease();
        }
        else
        {
            drvI2cSwSdaLow();
        }

        drvI2cSwDelayHalfPeriod();
        drvI2cSwSclRelease();
        if (drvI2cSwWaitSclHigh(timeout_ms) != DRV_I2C_SW_ACK)
        {
            return DRV_I2C_SW_TIMEOUT;
        }

        drvI2cSwDelayHalfPeriod();
        drvI2cSwSclLow();
        drvI2cSwDelayHalfPeriod();
    }

    drvI2cSwSdaRelease();
    drvI2cSwDelayHalfPeriod();
    drvI2cSwSclRelease();
    if (drvI2cSwWaitSclHigh(timeout_ms) != DRV_I2C_SW_ACK)
    {
        return DRV_I2C_SW_TIMEOUT;
    }

    drvI2cSwDelayHalfPeriod();
    ack = (drvI2cSwSdaRead() == 0) ? DRV_I2C_SW_ACK : DRV_I2C_SW_NACK;
    drvI2cSwSclLow();
    drvI2cSwDelayHalfPeriod();
    return ack;
}

/* Receive one byte MSB first and drive ACK (send_ack != 0) or NACK. */
static int drvI2cSwReceiveByte(uint8_t *value,
                               const int send_ack,
                               const uint32_t timeout_ms)
{
    int bit;
    uint8_t result = 0;

    drvI2cSwSdaRelease();

    for (bit = 7; bit >= 0; --bit)
    {
        drvI2cSwDelayHalfPeriod();
        drvI2cSwSclRelease();
        if (drvI2cSwWaitSclHigh(timeout_ms) != DRV_I2C_SW_ACK)
        {
            return DRV_I2C_SW_TIMEOUT;
        }

        drvI2cSwDelayHalfPeriod();
        result = (uint8_t)((result << 1) | (drvI2cSwSdaRead() ? 1U : 0U));
        drvI2cSwSclLow();
        drvI2cSwDelayHalfPeriod();
    }

    if (send_ack != 0)
    {
        drvI2cSwSdaLow();
    }
    else
    {
        drvI2cSwSdaRelease();
    }

    drvI2cSwDelayHalfPeriod();
    drvI2cSwSclRelease();
    if (drvI2cSwWaitSclHigh(timeout_ms) != DRV_I2C_SW_ACK)
    {
        return DRV_I2C_SW_TIMEOUT;
    }

    drvI2cSwDelayHalfPeriod();
    drvI2cSwSclLow();
    drvI2cSwDelayHalfPeriod();
    drvI2cSwSdaRelease();

    *value = result;
    return DRV_I2C_SW_ACK;
}

/* Emit START (or repeated START) plus the 7-bit address and R/W bit. */
static int drvI2cSwSendAddress(const uint8_t dev_addr,
                               const int read,
                               const uint32_t timeout_ms)
{
    const uint8_t address_byte =
        (uint8_t)(((uint32_t)dev_addr << 1) | (read != 0 ? 1U : 0U));

    if (drvI2cSwStartCondition(timeout_ms) != DRV_I2C_SW_ACK)
    {
        return DRV_I2C_SW_TIMEOUT;
    }

    if (drvI2cSwSendByte(address_byte, timeout_ms) != DRV_I2C_SW_ACK)
    {
        return DRV_I2C_SW_NACK;
    }

    return DRV_I2C_SW_ACK;
}

static uint32_t drvI2cSwEffectiveTimeoutMs(const uint32_t timeout_ms)
{
    return (timeout_ms == 0U) ? (uint32_t)DRV_I2C_SW_DEFAULT_TIMEOUT_MS
                              : timeout_ms;
}

/* -------------------------------------------------------------------------
 * Public API used by drv_i2c.c.
 * ------------------------------------------------------------------------- */

int drv_i2c_sw_init(const struct DeviceI2CConfig *config)
{
    gpio_config_t pin_cfg = {0};

    if (config == NULL)
    {
        return 1;
    }

    if (config->sda_pin < 0 || config->scl_pin < 0
        || config->sda_pin == config->scl_pin
        || config->sda_pin >= GPIO_NUM_MAX || config->scl_pin >= GPIO_NUM_MAX)
    {
        PLATFORM_LOGE(LOG_TAG, "Invalid software i2c pins sda=%d scl=%d.",
                      config->sda_pin,
                      config->scl_pin);
        return 1;
    }

    pin_cfg.pin_bit_mask = (1ULL << (uint32_t)config->sda_pin)
        | (1ULL << (uint32_t)config->scl_pin);
    pin_cfg.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    pin_cfg.pull_up_en = (config->sda_pullup_en != 0U
                          || config->scl_pullup_en != 0U)
        ? GPIO_PULLUP_ENABLE
        : GPIO_PULLUP_DISABLE;
    pin_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    pin_cfg.intr_type = GPIO_INTR_DISABLE;

    if (gpio_config(&pin_cfg) != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to configure software i2c pins.");
        return 3;
    }

    g_sw_i2c_bus.sda_pin = config->sda_pin;
    g_sw_i2c_bus.scl_pin = config->scl_pin;
    g_sw_i2c_bus.half_period_us =
        (config->clk_speed_hz == 0U)
        ? (uint32_t)DRV_I2C_SW_HALF_PERIOD_MIN_US
        : (uint32_t)((500000U + config->clk_speed_hz - 1U)
                     / config->clk_speed_hz);

    if (g_sw_i2c_bus.half_period_us < (uint32_t)DRV_I2C_SW_HALF_PERIOD_MIN_US)
    {
        g_sw_i2c_bus.half_period_us = (uint32_t)DRV_I2C_SW_HALF_PERIOD_MIN_US;
    }

    drvI2cSwSdaRelease();
    drvI2cSwSclRelease();
    g_sw_i2c_bus.initialized = 1;

    PLATFORM_LOGI(LOG_TAG,
                  "Software i2c initialized, sda=%d scl=%d half_period_us=%u.",
                  config->sda_pin,
                  config->scl_pin,
                  g_sw_i2c_bus.half_period_us);
    return 0;
}

void drv_i2c_sw_deinit(void)
{
    if (g_sw_i2c_bus.initialized == 0U)
    {
        return;
    }

    (void)gpio_reset_pin((gpio_num_t)g_sw_i2c_bus.sda_pin);
    (void)gpio_reset_pin((gpio_num_t)g_sw_i2c_bus.scl_pin);
    g_sw_i2c_bus.initialized = 0;
    PLATFORM_LOGI(LOG_TAG, "Software i2c deinitialized.");
}

int drv_i2c_sw_write(const uint8_t dev_addr,
                     const uint8_t *data,
                     const uint32_t data_len,
                     const uint32_t timeout_ms)
{
    uint32_t index;
    const uint32_t timeout = drvI2cSwEffectiveTimeoutMs(timeout_ms);

    if (data == NULL || data_len == 0U || dev_addr > 0x7FU)
    {
        return 1;
    }

    if (g_sw_i2c_bus.initialized == 0U)
    {
        return 5;
    }

    if (drvI2cSwSendAddress(dev_addr, 0, timeout) != DRV_I2C_SW_ACK)
    {
        drvI2cSwStopCondition();
        return 2;
    }

    for (index = 0; index < data_len; ++index)
    {
        if (drvI2cSwSendByte(data[index], timeout) != DRV_I2C_SW_ACK)
        {
            drvI2cSwStopCondition();
            return 2;
        }
    }

    drvI2cSwStopCondition();
    return 0;
}

int drv_i2c_sw_read(const uint8_t dev_addr,
                    uint8_t *data,
                    const uint32_t data_len,
                    const uint32_t timeout_ms)
{
    uint32_t index;
    const uint32_t timeout = drvI2cSwEffectiveTimeoutMs(timeout_ms);

    if (data == NULL || data_len == 0U || dev_addr > 0x7FU)
    {
        return 1;
    }

    if (g_sw_i2c_bus.initialized == 0U)
    {
        return 5;
    }

    if (drvI2cSwSendAddress(dev_addr, 1, timeout) != DRV_I2C_SW_ACK)
    {
        drvI2cSwStopCondition();
        return 2;
    }

    for (index = 0; index < data_len; ++index)
    {
        const int send_ack = (index + 1U) < data_len;

        if (drvI2cSwReceiveByte(&data[index], send_ack, timeout)
            != DRV_I2C_SW_ACK)
        {
            drvI2cSwStopCondition();
            return 2;
        }
    }

    drvI2cSwStopCondition();
    return 0;
}

int drv_i2c_sw_write_read(const uint8_t dev_addr,
                          const uint8_t *write_data,
                          const uint32_t write_data_len,
                          uint8_t *read_data,
                          const uint32_t read_data_len,
                          const uint32_t timeout_ms)
{
    uint32_t index;
    const uint32_t timeout = drvI2cSwEffectiveTimeoutMs(timeout_ms);

    if (write_data == NULL || read_data == NULL
        || write_data_len == 0U || read_data_len == 0U
        || dev_addr > 0x7FU)
    {
        return 1;
    }

    if (g_sw_i2c_bus.initialized == 0U)
    {
        return 5;
    }

    if (drvI2cSwSendAddress(dev_addr, 0, timeout) != DRV_I2C_SW_ACK)
    {
        drvI2cSwStopCondition();
        return 2;
    }

    for (index = 0; index < write_data_len; ++index)
    {
        if (drvI2cSwSendByte(write_data[index], timeout) != DRV_I2C_SW_ACK)
        {
            drvI2cSwStopCondition();
            return 2;
        }
    }

    if (drvI2cSwSendAddress(dev_addr, 1, timeout) != DRV_I2C_SW_ACK)
    {
        drvI2cSwStopCondition();
        return 2;
    }

    for (index = 0; index < read_data_len; ++index)
    {
        const int send_ack = (index + 1U) < read_data_len;

        if (drvI2cSwReceiveByte(&read_data[index], send_ack, timeout)
            != DRV_I2C_SW_ACK)
        {
            drvI2cSwStopCondition();
            return 2;
        }
    }

    drvI2cSwStopCondition();
    return 0;
}
