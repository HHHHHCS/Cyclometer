#pragma once

#include "drv_uart.h"


enum GNSSUartAttributeID
{
    GNSS_UART_ATTR_ID_0,
    GNSS_UART_ATTR_ID_DEFAULT = GNSS_UART_ATTR_ID_0,
    GNSS_UART_ATTR_ID_MAX,
};

typedef struct UartAttribute GNSSUartAttribute_t;

const GNSSUartAttribute_t *get_gnss_uart_attr_by_id(const enum GNSSUartAttributeID idx);