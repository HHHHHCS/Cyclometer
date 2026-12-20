#include <stddef.h>

#include "sdcard/sdcard_cfg.h"

static const SDCardAttribute_t g_sdcard_attr_list[] =
{
    {
        .clk_pin = 36,
        .cmd_pin = 37,
        .dat0_pin = 40,
        .dat1_pin = 41,
        .dat2_pin = 39,
        .dat3_pin = 38,
    },
};
static const size_t g_sdcard_attr_num = sizeof(g_sdcard_attr_list) /
                                        sizeof(SDCardAttribute_t);

const SDCardAttribute_t *get_sdcard_attr_by_id(const enum SDCardAttributeID idx)
{
    if (idx >= g_sdcard_attr_num)
    {
        return NULL;
    }

    return &g_sdcard_attr_list[idx];
}
