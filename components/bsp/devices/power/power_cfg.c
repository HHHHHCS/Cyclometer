#include <stddef.h>

#include "power/power_cfg.h"

static const PowerAttribute_t g_power_attr_list[] =
{
    {
        .charge_status_pin = 3,
        /* ADC_BAT is now wired to IO1 (ESP32-S3 ADC1 channel 0). The earlier
         * IO2 (ADC1_CH1) and IO46 wiring is no longer used. IO46 has no ADC
         * channel and is not configured or sampled here. */
        .battery_adc_pin = 1,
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
