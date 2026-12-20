#pragma once

#include "drv_uart.h"

/* GNSS UART link config. The module runs at 115200 baud; the remaining link
 * parameters match the shared DEFAULT_UART_CONFIG. Kept GNSS-local so changing
 * the baud here cannot affect any other device's UART. */
#define GNSS_UART_CONFIG { \
    .baud_rate = 115200, \
    .data_bits = DEVICE_UART_DATA_BITS_8, \
    .parity = DEVICE_UART_PARITY_DISABLE, \
    .stop_bits = DEVICE_UART_STOP_BITS_1, \
    .flow_ctrl = DEVICE_UART_FLOWCTRL_DISABLE, \
    .source_clk = DEVICE_UART_SOURCE_CLOCK_APB, \
    .rx_flow_ctrl_thresh = 0, \
}


enum GNSSAttributeID
{
    GNSS_ATTR_ID_0,
    GNSS_ATTR_ID_DEFAULT = GNSS_ATTR_ID_0,
    GNSS_ATTR_ID_MAX,
};

typedef struct GNSSAttribute
{
    struct UartAttribute uart_attr;
    int pps_pin;
} GNSSAttribute_t;

const GNSSAttribute_t *get_gnss_attr_by_id(const enum GNSSAttributeID idx);

int get_gnss_pps_pin(void);
