#include <stddef.h>

#include "gnss/gnss_cfg.h"


static const GNSSUartAttribute_t g_gnss_uart_attr_list[] =
{
    {
        DEVICE_UART_PORT_0,
        43,
        44,
        DEVICE_UART_PIN_NO_CHANGE,
        DEVICE_UART_PIN_NO_CHANGE,
        DEFAULT_UART_CONFIG,
        2048,
        0,
        20,
        NULL,
        0,
    },
};
static const size_t g_gnss_uart_attr_num = sizeof(g_gnss_uart_attr_list) /
                                            sizeof(GNSSUartAttribute_t);

inline const GNSSUartAttribute_t *get_gnss_uart_attr_by_id(const enum GNSSUartAttributeID idx)
{
    if (idx >= g_gnss_uart_attr_num)
    {
        return NULL;
    }

    return &g_gnss_uart_attr_list[idx];
}
