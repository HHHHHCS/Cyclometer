#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Generic ESP32-S3 ADC oneshot bus driver.
 *
 * The unit and channel are resolved from the GPIO pin at init time, so callers
 * only have to know their board pin. The driver owns the adc_oneshot unit and
 * the curve-fitting calibration handle; it returns raw averaged samples and the
 * calibrated pin voltage in mV, but never applies any board-level divider math. */

enum
{
    ADC_OK = 0,
    /* NULL attribute/pin, or the pin could not be mapped to a channel with
     * ESP_ERR_INVALID_ARG. */
    ADC_ERR_INVALID_ARG = 1,
    /* The pin has no ADC channel (ESP_ERR_NOT_FOUND from the pin mapping). */
    ADC_ERR_PIN_NOT_ADC = 2,
    /* ADC unit creation or the generic pin-to-channel mapping failed. */
    ADC_ERR_UNIT_INIT = 3,
    /* The ADC channel could not be configured. */
    ADC_ERR_CHANNEL_CONFIG = 4,
    /* The attribute is not the currently initialized ADC instance. */
    ADC_ERR_NOT_INITIALIZED = 5,
    /* A raw sample could not be read. */
    ADC_ERR_READ = 6,
    /* A raw sample could not be converted to a voltage. */
    ADC_ERR_CONVERT = 7,
};

#define ADC_DEFAULT_SAMPLE_COUNT (8U)

struct AdcAttribute
{
    int pin;
    /* Number of samples averaged per read; 0 selects ADC_DEFAULT_SAMPLE_COUNT. */
    uint32_t sample_count;
};

#define DEFAULT_ADC_CONFIG { \
    .sample_count = ADC_DEFAULT_SAMPLE_COUNT, \
}

struct AdcReading
{
    int raw;        /* Averaged raw ADC sample. */
    int channel_mv; /* Calibrated pin voltage in mV; 0 when calibration is unavailable. */
};

int device_adc_init(const struct AdcAttribute *attr);
void device_adc_deinit(const struct AdcAttribute *attr);

/* Returns 1 when the initialized instance has a working calibration handle. */
int device_adc_is_calibrated(const struct AdcAttribute *attr);

/* Averages attr->sample_count raw samples and, when calibrated, converts the
 * average to mV into out->channel_mv. */
int device_adc_read(const struct AdcAttribute *attr, struct AdcReading *out);

#ifdef __cplusplus
}
#endif
