#include <stddef.h>

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"

#include "drv_adc.h"

#include "platform_abstraction/platform_log.h"

#ifndef LOG_TAG
#define LOG_TAG ("drv_adc")
#endif

/* Default ESP32-S3 ADC setup: ADC1 avoids the Wi-Fi coexistence constraints
 * that affect ADC2, 12 dB attenuation covers the widest input range, and the
 * default bitwidth selects the widest resolution. */
#define DEVICE_ADC_DEFAULT_UNIT (ADC_UNIT_1)
#define DEVICE_ADC_ATTEN (ADC_ATTEN_DB_12)
#define DEVICE_ADC_BITWIDTH (ADC_BITWIDTH_DEFAULT)

struct DeviceAdcState
{
    uint8_t adc_ready;
    uint8_t cali_ready;

    int pin;
    uint32_t sample_count;
    adc_unit_t unit;
    adc_channel_t channel;
    adc_oneshot_unit_handle_t unit_handle;
    adc_cali_handle_t cali_handle;
};

static struct DeviceAdcState g_device_adc_state = {
    .pin = -1,
};

static void deviceAdcRelease(const struct AdcAttribute *attr)
{
    if (attr != NULL && g_device_adc_state.adc_ready && attr->pin != g_device_adc_state.pin)
    {
        return;
    }

    if (g_device_adc_state.cali_handle != NULL)
    {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        (void)adc_cali_delete_scheme_curve_fitting(g_device_adc_state.cali_handle);
#endif
        g_device_adc_state.cali_handle = NULL;
    }

    if (g_device_adc_state.unit_handle != NULL)
    {
        (void)adc_oneshot_del_unit(g_device_adc_state.unit_handle);
        g_device_adc_state.unit_handle = NULL;
    }

    g_device_adc_state.pin = -1;
    g_device_adc_state.cali_ready = 0;
    g_device_adc_state.adc_ready = 0;
}

int device_adc_init(const struct AdcAttribute *attr)
{
    adc_oneshot_unit_init_cfg_t unit_config;
    adc_oneshot_chan_cfg_t chan_config;
    adc_unit_t unit = DEVICE_ADC_DEFAULT_UNIT;
    adc_channel_t channel = ADC_CHANNEL_0;
    esp_err_t err;

    if (attr == NULL || attr->pin < 0)
    {
        return ADC_ERR_INVALID_ARG;
    }

    /* Derive the unit/channel from the configured pin instead of hard-coding a
     * channel, so the caller's pinout decides whether the measurement is
     * possible at all. */
    err = adc_oneshot_io_to_channel(attr->pin, &unit, &channel);
    if (err == ESP_ERR_NOT_FOUND)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Pin IO%d has no ADC channel, err=0x%x.",
                      attr->pin,
                      (unsigned int)err);
        return ADC_ERR_PIN_NOT_ADC;
    }
    if (err == ESP_ERR_INVALID_ARG)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Pin IO%d is not a valid ADC pin, err=0x%x.",
                      attr->pin,
                      (unsigned int)err);
        return ADC_ERR_INVALID_ARG;
    }
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to map pin IO%d to an ADC channel, err=0x%x.",
                      attr->pin,
                      (unsigned int)err);
        return ADC_ERR_UNIT_INIT;
    }

    /* Drop any previous instance so a re-init cannot leak the unit. */
    deviceAdcRelease(NULL);

    unit_config = (adc_oneshot_unit_init_cfg_t){
        .unit_id = unit,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };

    err = adc_oneshot_new_unit(&unit_config, &g_device_adc_state.unit_handle);
    if (err != ESP_OK)
    {
        g_device_adc_state.unit_handle = NULL;
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to create ADC unit %d, err=0x%x.",
                      (int)unit,
                      (unsigned int)err);
        return ADC_ERR_UNIT_INIT;
    }

    chan_config = (adc_oneshot_chan_cfg_t){
        .atten = DEVICE_ADC_ATTEN,
        .bitwidth = DEVICE_ADC_BITWIDTH,
    };

    err = adc_oneshot_config_channel(g_device_adc_state.unit_handle, channel, &chan_config);
    if (err != ESP_OK)
    {
        (void)adc_oneshot_del_unit(g_device_adc_state.unit_handle);
        g_device_adc_state.unit_handle = NULL;
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to configure ADC channel %d, err=0x%x.",
                      (int)channel,
                      (unsigned int)err);
        return ADC_ERR_CHANNEL_CONFIG;
    }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    {
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = unit,
            .chan = channel,
            .atten = DEVICE_ADC_ATTEN,
            .bitwidth = DEVICE_ADC_BITWIDTH,
        };

        err = adc_cali_create_scheme_curve_fitting(&cali_config, &g_device_adc_state.cali_handle);
        if (err == ESP_OK)
        {
            g_device_adc_state.cali_ready = 1;
        }
        else
        {
            g_device_adc_state.cali_handle = NULL;
            PLATFORM_LOGW(LOG_TAG,
                          "ADC calibration unavailable, err=0x%x; raw samples are still "
                          "reported but channel_mv stays 0.",
                          (unsigned int)err);
        }
    }
#endif

    g_device_adc_state.pin = attr->pin;
    g_device_adc_state.unit = unit;
    g_device_adc_state.channel = channel;
    g_device_adc_state.sample_count =
        (attr->sample_count == 0) ? ADC_DEFAULT_SAMPLE_COUNT : attr->sample_count;
    g_device_adc_state.adc_ready = 1;

    PLATFORM_LOGI(LOG_TAG,
                  "ADC ready: pin=IO%d unit=%d channel=%d atten=12dB calibrated=%d.",
                  attr->pin,
                  (int)unit,
                  (int)channel,
                  (int)g_device_adc_state.cali_ready);
    return ADC_OK;
}

void device_adc_deinit(const struct AdcAttribute *attr)
{
    if (attr != NULL && g_device_adc_state.adc_ready && attr->pin != g_device_adc_state.pin)
    {
        /* Not the instance this attribute refers to. */
        return;
    }

    if (!g_device_adc_state.adc_ready && g_device_adc_state.unit_handle == NULL &&
        g_device_adc_state.cali_handle == NULL)
    {
        return;
    }

    deviceAdcRelease(attr);
    PLATFORM_LOGI(LOG_TAG, "ADC deinitialized.");
}

int device_adc_is_calibrated(const struct AdcAttribute *attr)
{
    if (attr == NULL || !g_device_adc_state.adc_ready || attr->pin != g_device_adc_state.pin)
    {
        return 0;
    }

    return g_device_adc_state.cali_ready ? 1 : 0;
}

int device_adc_read(const struct AdcAttribute *attr, struct AdcReading *out)
{
    uint32_t sample_count;
    int64_t raw_sum = 0;
    int raw_avg;
    int channel_mv = 0;
    uint32_t sample;

    if (attr == NULL || out == NULL)
    {
        return ADC_ERR_INVALID_ARG;
    }

    out->raw = 0;
    out->channel_mv = 0;

    if (!g_device_adc_state.adc_ready || attr->pin != g_device_adc_state.pin)
    {
        return ADC_ERR_NOT_INITIALIZED;
    }

    sample_count = (attr->sample_count == 0) ? ADC_DEFAULT_SAMPLE_COUNT : attr->sample_count;

    for (sample = 0; sample < sample_count; ++sample)
    {
        int raw = 0;

        if (adc_oneshot_read(g_device_adc_state.unit_handle, g_device_adc_state.channel, &raw) != ESP_OK)
        {
            PLATFORM_LOGE(LOG_TAG, "Failed to read an ADC sample.");
            return ADC_ERR_READ;
        }

        raw_sum += raw;
    }

    raw_avg = (int)(raw_sum / (int64_t)sample_count);
    out->raw = raw_avg;

    if (g_device_adc_state.cali_ready)
    {
        if (adc_cali_raw_to_voltage(g_device_adc_state.cali_handle, raw_avg, &channel_mv) != ESP_OK)
        {
            PLATFORM_LOGE(LOG_TAG, "Failed to convert the ADC sample to a voltage.");
            return ADC_ERR_CONVERT;
        }

        out->channel_mv = channel_mv;
    }

    return ADC_OK;
}
