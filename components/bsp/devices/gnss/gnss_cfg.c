#include <stddef.h>

#include "gnss/gnss_cfg.h"


static const GNSSAttribute_t g_gnss_attr_list[] =
{
    {
        .uart_attr = {
            .port_id = DEVICE_UART_PORT_1,
            .tx_pin = 16,
            .rx_pin = 15,
            .rts_pin = DEVICE_UART_PIN_NO_CHANGE,
            .cts_pin = DEVICE_UART_PIN_NO_CHANGE,
            .port_cfg = GNSS_UART_CONFIG,
            .rx_buf_size = 2048,
            .tx_buf_size = 0,
            .drv_q_size = 20,
            .drv_q = NULL,
            .intr_alloc_flags = 0,
        },
        .pps_pin = 17,
    },
};
static const size_t g_gnss_attr_num = sizeof(g_gnss_attr_list) /
                                      sizeof(GNSSAttribute_t);

const GNSSAttribute_t *get_gnss_attr_by_id(const enum GNSSAttributeID idx)
{
    if (idx >= g_gnss_attr_num)
    {
        return NULL;
    }

    return &g_gnss_attr_list[idx];
}

int get_gnss_pps_pin(void)
{
    return get_gnss_attr_by_id(GNSS_ATTR_ID_DEFAULT)->pps_pin;
}
