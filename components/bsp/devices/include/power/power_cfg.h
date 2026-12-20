#pragma once

/* New-board power-domain board signals, grouped here because both belong to
 * the same power subsystem:
 *   - charge status / charging indicator input = IO3
 *   - battery voltage ("ADC battery measurement") = IO2
 *
 * Hardware history: ADC_BAT was first wired to IO46, which has no ADC channel
 * on ESP32-S3 (ADC1 covers GPIO1-GPIO10 and ADC2 covers GPIO11-GPIO20) and is
 * also a boot/ROM-print strapping pin. On 2026-12-20 ADC_BAT was rewired; an
 * ADC1 channel scan showed the signal actually lands on IO2 (ADC1_CH1, ~362 mV
 * versus the meter's ~370 mV), while IO1 (ADC1_CH0) only read leakage. The
 * original IO46 wire is now disconnected and is not used by the power driver.
 * IO2 must stay exclusive to ADC_BAT in firmware.
 *
 * Config fields only: the driver derives the ADC unit/channel from the pin at
 * runtime (adc_oneshot_io_to_channel). battery_divider_num/battery_divider_den
 * are the pack-to-pin divider ratio (battery_mv = channel_mv * num / den):
 * schematic R42=100k from VBAT to ADC_BAT and R46=10k from ADC_BAT to GND give
 * (100k + 10k) / 10k = 11/1. C28 (104, 100 nF) is across R46. The
 * charge-status active level is still unknown and deliberately not encoded. */
enum PowerAttributeID
{
    POWER_ATTR_ID_0,
    POWER_ATTR_ID_DEFAULT = POWER_ATTR_ID_0,
    POWER_ATTR_ID_MAX,
};

typedef struct PowerAttribute
{
    int charge_status_pin;
    int battery_adc_pin;
    int battery_divider_num;
    int battery_divider_den;
} PowerAttribute_t;

const PowerAttribute_t *get_power_attr_by_id(enum PowerAttributeID idx);
