#include <stddef.h>

#include "power/power_cfg.h"

static const PowerAttribute_t g_power_attr_list[] =
{
    {
        .charge_status_pin = 3,
        .battery_adc_pin = 46,
        /* Unset until the board divider is measured; the driver then reports
         * the ADC channel voltage only instead of guessing the pack voltage. */
        .battery_divider_num = 0,
        .battery_divider_den = 0,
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
