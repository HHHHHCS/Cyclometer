#include <stddef.h>

#include "buzzer/buzzer_cfg.h"

static const BuzzerAttribute_t g_buzzer_attr_list[] =
{
    {
        .pwm_pin = 18,
    },
};
static const size_t g_buzzer_attr_num = sizeof(g_buzzer_attr_list) /
                                        sizeof(BuzzerAttribute_t);

const BuzzerAttribute_t *get_buzzer_attr_by_id(const enum BuzzerAttributeID idx)
{
    if (idx >= g_buzzer_attr_num)
    {
        return NULL;
    }

    return &g_buzzer_attr_list[idx];
}
