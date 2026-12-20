#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"

#include "drv_adc.h"

#include "power.h"
#include "power/power_cfg.h"

#include "platform_abstraction/platform_log.h"

#ifndef LOG_TAG
#define LOG_TAG ("power")
#endif

#define POWER_BATTERY_SAMPLES (8)

struct PowerState
{
    uint8_t charge_pin_configured;
    uint8_t adc_ready;
    int init_error;

    int charge_status_pin;
    int battery_adc_pin;
    struct AdcAttribute adc_attr;
    int divider_num;
    int divider_den;
};

static struct PowerState g_power_state = {
    .init_error = POWER_ERR_NOT_INITIALIZED,
};

static int powerConfigureChargePin(const int pin)
{
    gpio_config_t io_config;
    esp_err_t err;

    if (pin < 0)
    {
        return POWER_ERR_CHARGE_PIN;
    }

    io_config.pin_bit_mask = (1ULL << (uint32_t)pin);
    io_config.mode = GPIO_MODE_INPUT;
    /* The charge-status line has no internal pull-up/pull-down; keep both
     * disabled so the board's external network decides the level. */
    io_config.pull_up_en = GPIO_PULLUP_DISABLE;
    io_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_config.intr_type = GPIO_INTR_DISABLE;

    err = gpio_config(&io_config);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to configure charge-status pin IO%d as input, err=0x%x.",
                      pin,
                      (unsigned int)err);
        return POWER_ERR_CHARGE_PIN;
    }

    return POWER_OK;
}

static int powerInitAdc(const int pin)
{
    int ret;

    g_power_state.adc_attr.pin = pin;
    g_power_state.adc_attr.sample_count = POWER_BATTERY_SAMPLES;

    ret = device_adc_init(&g_power_state.adc_attr);
    if (ret == ADC_ERR_PIN_NOT_ADC || ret == ADC_ERR_INVALID_ARG)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Battery ADC pin IO%d has no ADC channel, err=%d. IO46 is outside "
                      "ADC1 (GPIO1-GPIO10) and ADC2 (GPIO11-GPIO20) and is also a boot/ROM-print "
                      "strapping pin, so it cannot measure the battery.",
                      pin,
                      ret);
        PLATFORM_LOGE(LOG_TAG,
                      "Move the battery divider to an ADC-capable free pin such as IO8 "
                      "(ADC1_CH7) and update components/bsp/devices/power/power_cfg.c; keep "
                      "the divider input below the ~2800 mV 12 dB range.");
        return POWER_ERR_PIN_NOT_ADC;
    }
    if (ret != ADC_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to initialize the battery ADC on pin IO%d, err=%d.",
                      pin,
                      ret);
        return POWER_ERR_ADC_INIT;
    }

    PLATFORM_LOGI(LOG_TAG,
                  "Battery ADC ready: pin=IO%d calibrated=%d.",
                  pin,
                  device_adc_is_calibrated(&g_power_state.adc_attr));
    return POWER_OK;
}

int powerInit(void)
{
    const PowerAttribute_t *attr;
    int charge_ret;

    attr = get_power_attr_by_id(POWER_ATTR_ID_DEFAULT);
    if (attr == NULL)
    {
        PLATFORM_LOGE(LOG_TAG, "Power-domain config is missing.");
        g_power_state.init_error = POWER_ERR_CONFIG_MISSING;
        return POWER_ERR_CONFIG_MISSING;
    }

    g_power_state.charge_status_pin = attr->charge_status_pin;
    g_power_state.battery_adc_pin = attr->battery_adc_pin;
    g_power_state.divider_num = attr->battery_divider_num;
    g_power_state.divider_den = attr->battery_divider_den;

    /* The charge-status input is wired first and independently, so a missing
     * ADC measurement never hides the charging indication. */
    charge_ret = powerConfigureChargePin(g_power_state.charge_status_pin);
    if (charge_ret != POWER_OK)
    {
        g_power_state.init_error = charge_ret;
        return charge_ret;
    }
    g_power_state.charge_pin_configured = 1;

    if (g_power_state.divider_num <= 0 || g_power_state.divider_den <= 0)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "Battery divider ratio is not configured (num=%d den=%d); battery_mv will "
                      "stay invalid and only channel_mv is reported. Fill in "
                      "battery_divider_num/battery_divider_den in power_cfg.c once known.",
                      g_power_state.divider_num,
                      g_power_state.divider_den);
    }

    g_power_state.init_error = powerInitAdc(g_power_state.battery_adc_pin);
    g_power_state.adc_ready = (g_power_state.init_error == POWER_OK) ? 1 : 0;
    return g_power_state.init_error;
}

void powerDeinit(void)
{
    device_adc_deinit(&g_power_state.adc_attr);

    /* The charge-status pin is left as a floating input on purpose: resetting
     * it would re-enable the SoC pull-up, which this signal must not have. */
    g_power_state.charge_pin_configured = 0;
    g_power_state.adc_ready = 0;
    g_power_state.init_error = POWER_ERR_NOT_INITIALIZED;
    PLATFORM_LOGI(LOG_TAG, "Power ADC deinitialized.");
}

int powerIsReady(void)
{
    return g_power_state.adc_ready ? 1 : 0;
}

int powerReadBattery(BatteryReading *out)
{
    struct AdcReading reading;
    int ret;

    if (out == NULL)
    {
        return POWER_ERR_INVALID_ARG;
    }

    out->raw = 0;
    out->channel_mv = 0;
    out->battery_mv = 0;
    out->battery_valid = 0;

    if (!g_power_state.adc_ready)
    {
        return g_power_state.init_error != POWER_OK ? g_power_state.init_error
                                                    : POWER_ERR_NOT_INITIALIZED;
    }

    ret = device_adc_read(&g_power_state.adc_attr, &reading);
    if (ret != ADC_OK)
    {
        if (ret == ADC_ERR_CONVERT)
        {
            PLATFORM_LOGE(LOG_TAG, "Failed to convert the battery ADC sample to voltage.");
        }
        else
        {
            PLATFORM_LOGE(LOG_TAG, "Failed to read the battery ADC sample.");
        }
        return POWER_ERR_ADC_READ;
    }

    out->raw = reading.raw;
    out->channel_mv = reading.channel_mv;

    if (g_power_state.divider_num > 0 && g_power_state.divider_den > 0 && reading.channel_mv > 0)
    {
        /* battery_mv = channel_mv * divider_num / divider_den. */
        out->battery_mv = (int)(((int64_t)reading.channel_mv * g_power_state.divider_num) /
                                g_power_state.divider_den);
        out->battery_valid = 1;
    }

    return POWER_OK;
}

int powerReadChargeStatus(int *level)
{
    if (level == NULL)
    {
        return POWER_ERR_INVALID_ARG;
    }

    *level = 0;

    if (!g_power_state.charge_pin_configured)
    {
        return POWER_ERR_NOT_INITIALIZED;
    }

    *level = gpio_get_level((gpio_num_t)g_power_state.charge_status_pin) ? 1 : 0;
    return POWER_OK;
}
