#include <stddef.h>

#include "power/power_cfg.h"

static const PowerAttribute_t g_power_attr_list[] =
{
    {
        .charge_status_pin = 3,
        /* ADC_BAT is wired to IO2 (ESP32-S3 ADC1 channel 1). A board scan
         * found the divider signal on IO2 (~362 mV, matching the meter's
         * ~370 mV); IO1 read only leakage. IO46 is disconnected; it has no ADC
         * channel and is not configured or sampled here. */
        .battery_adc_pin = 2,
        /* Schematic: VBAT -- R42 100k -- ADC_BAT -- R46 10k -- GND (C28 104
         * across R46), so VBAT = ADC_BAT * (100 + 10) / 10 = ADC_BAT * 11. */
        .battery_divider_num = 11,
        .battery_divider_den = 1,
    },
};
static const size_t g_power_attr_num = sizeof(g_power_attr_list) /
                                       sizeof(PowerAttribute_t);

const PowerAttribute_t *get_power_attr_by_id(const enum PowerAttributeID idx)
{
    if (idx >= g_power_attr_num)
    {
        return NULL;
    }

    return &g_power_attr_list[idx];
}
