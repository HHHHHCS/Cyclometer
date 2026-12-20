#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* New-board power-domain public API: battery voltage via ADC1 oneshot and the
 * charge-status input.
 *
 * Pins come from get_power_attr_by_id() (devices/power/power_cfg.c). ADC_BAT is
 * wired to IO1 (ADC1_CH0); IO46 has no ADC channel and the earlier IO2 wiring
 * is no longer used or sampled.
 * powerInit() still
 * returns POWER_ERR_PIN_NOT_ADC for any configured pin without an ADC channel
 * (ADC1 is GPIO1-10, ADC2 is GPIO11-20 on ESP32-S3) instead of pretending to
 * measure a voltage. The battery divider ratio is a config field
 * (battery_divider_num / battery_divider_den); the board schematic's
 * R42=100k / R46=10k divider is configured as 11/1, so battery_mv is
 * channel_mv * 11 when the reading is valid. */

enum PowerStatus
{
    POWER_OK = 0,
    POWER_ERR_INVALID_ARG = 1,
    POWER_ERR_CONFIG_MISSING = 2,
    POWER_ERR_CHARGE_PIN = 3,
    POWER_ERR_PIN_NOT_ADC = 4,
    POWER_ERR_ADC_INIT = 5,
    POWER_ERR_ADC_READ = 6,
    POWER_ERR_NOT_INITIALIZED = 7,
};

typedef struct BatteryReading
{
    int raw;                /* Latest raw ADC sample. */
    int channel_mv;         /* Calibrated voltage at the ADC pin, in mV. */
    int battery_mv;         /* Pack voltage, in mV; only valid when battery_valid == 1. */
    uint8_t battery_valid;  /* 1 when the configured divider ratio produced battery_mv. */
} BatteryReading;

/* Configures the charge-status input and, when the configured pin has an ADC
 * channel, starts the ADC1 oneshot unit plus curve-fitting calibration. */
int powerInit(void);

/* Releases the ADC unit/calibration. The charge-status pin is intentionally
 * left as a floating input (no internal pull-up/pull-down is ever enabled). */
void powerDeinit(void);

/* Returns 1 when the ADC path is initialized, otherwise 0. The charge-status
 * input stays readable through powerReadChargeStatus() even when it is 0. */
int powerIsReady(void);

/* Samples the battery ADC and fills *out. Returns POWER_ERR_NOT_INITIALIZED
 * when the ADC path never came up, POWER_ERR_INVALID_ARG on a NULL argument,
 * POWER_ERR_ADC_READ when the sample failed, and POWER_OK otherwise (with
 * battery_valid telling whether battery_mv is meaningful). */
int powerReadBattery(BatteryReading *out);

/* Reads the charge-status pin level (0/1) into *level. */
int powerReadChargeStatus(int *level);

#ifdef __cplusplus
}
#endif
