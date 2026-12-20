#include <stddef.h>

#include "sdcard/sdcard_cfg.h"

static const SDCardAttribute_t g_sdcard_attr_list[] =
{
    {
        /* TF card in SPI mode: DO=IO40, DI=IO41, CLK=IO39, CS=IO38.
         * DI is card data-in (host MOSI); DO is card data-out (host MISO). */
        .clk_pin = 39,
        .mosi_pin = 41,
        .miso_pin = 40,
        .cs_pin = 38,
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
