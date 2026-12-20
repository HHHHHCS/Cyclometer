#pragma once

/* New-board power-domain board signals, grouped here because both belong to
 * the same power subsystem:
 *   - charge status / charging indicator input = IO3
 *   - battery voltage ("ADC battery measurement") = IO46
 *
 * The pins stay exactly as given by the user, but IO46 is NOT usable for the
 * battery ADC: ESP32-S3 ADC1 covers GPIO1-GPIO10 and ADC2 covers
 * GPIO11-GPIO20, and IO46 is also a boot/ROM-print strapping pin. The driver
 * (devices/power/power.c) reports that explicitly instead of failing silently;
 * move battery_adc_pin to a free ADC pin such as IO8 (ADC1_CH7).
 *
 * Config fields only: the driver derives the ADC unit/channel from the pin at
 * runtime (adc_oneshot_io_to_channel). battery_divider_num/battery_divider_den
 * are the pack-to-pin divider ratio (battery_mv = channel_mv * num / den) and
 * are 0/0 = unset because the board's resistor values were never measured;
 * fill them in once known. The charge-status active level is still unknown and
 * deliberately not encoded. */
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
