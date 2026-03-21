#pragma once

#include <stdint.h>

typedef int32_t DeviceUartPortId;

enum
{
    DEVICE_UART_PORT_0 = 0,
    DEVICE_UART_PORT_1 = 1,
    DEVICE_UART_PORT_2 = 2,
    DEVICE_UART_PIN_NO_CHANGE = -1,
};

enum DeviceUartDataBits
{
    DEVICE_UART_DATA_BITS_5 = 5,
    DEVICE_UART_DATA_BITS_6 = 6,
    DEVICE_UART_DATA_BITS_7 = 7,
    DEVICE_UART_DATA_BITS_8 = 8,
};

enum DeviceUartParity
{
    DEVICE_UART_PARITY_DISABLE = 0,
    DEVICE_UART_PARITY_EVEN = 1,
    DEVICE_UART_PARITY_ODD = 2,
};

enum DeviceUartStopBits
{
    DEVICE_UART_STOP_BITS_1 = 1,
    DEVICE_UART_STOP_BITS_2 = 2,
};

enum DeviceUartFlowControl
{
    DEVICE_UART_FLOWCTRL_DISABLE = 0,
    DEVICE_UART_FLOWCTRL_ENABLE = 1,
};

enum DeviceUartSourceClock
{
    DEVICE_UART_SOURCE_CLOCK_DEFAULT = 0,
    DEVICE_UART_SOURCE_CLOCK_APB = 1,
};

struct DeviceUartConfig
{
    uint32_t baud_rate;
    enum DeviceUartDataBits data_bits;
    enum DeviceUartParity parity;
    enum DeviceUartStopBits stop_bits;
    enum DeviceUartFlowControl flow_ctrl;
    enum DeviceUartSourceClock source_clk;
    uint8_t rx_flow_ctrl_thresh;
};

#define DEFAULT_UART_CONFIG { \
    .baud_rate = 9600, \
    .data_bits = DEVICE_UART_DATA_BITS_8, \
    .parity = DEVICE_UART_PARITY_DISABLE, \
    .stop_bits = DEVICE_UART_STOP_BITS_1, \
    .flow_ctrl = DEVICE_UART_FLOWCTRL_DISABLE, \
    .source_clk = DEVICE_UART_SOURCE_CLOCK_APB, \
    .rx_flow_ctrl_thresh = 0, \
}

struct UartAttribute
{
    DeviceUartPortId port_id;
    int tx_pin;
    int rx_pin;
    int rts_pin;
    int cts_pin;
    struct DeviceUartConfig port_cfg;

    uint32_t rx_buf_size;
    uint32_t tx_buf_size;

    uint32_t drv_q_size;
    void *drv_q;
    int intr_alloc_flags;
};

int device_uart_init(const struct UartAttribute *attr);

void device_uart_deinit(const struct UartAttribute *attr);

int device_uart_read(const struct UartAttribute *attr,
                    char *data,
                    uint32_t data_len,
                    uint32_t ticks_to_wait);

int device_uart_read_unblock(const struct UartAttribute *attr,
                             char *data,
                             uint32_t data_len);
