#include <stddef.h>

#include "driver/uart.h"

#include "drv_uart.h"

#include "platform_abstraction/platform_log.h"

#ifndef LOG_TAG
#define LOG_TAG ("drv_uart")
#endif

static uart_port_t deviceUartToNativePort(const DeviceUartPortId port_id)
{
    return (uart_port_t)port_id;
}

static uart_word_length_t deviceUartToNativeDataBits(const enum DeviceUartDataBits data_bits)
{
    switch (data_bits)
    {
        case DEVICE_UART_DATA_BITS_5:
            return UART_DATA_5_BITS;
        case DEVICE_UART_DATA_BITS_6:
            return UART_DATA_6_BITS;
        case DEVICE_UART_DATA_BITS_7:
            return UART_DATA_7_BITS;
        case DEVICE_UART_DATA_BITS_8:
        default:
            return UART_DATA_8_BITS;
    }
}

static uart_parity_t deviceUartToNativeParity(const enum DeviceUartParity parity)
{
    switch (parity)
    {
        case DEVICE_UART_PARITY_EVEN:
            return UART_PARITY_EVEN;
        case DEVICE_UART_PARITY_ODD:
            return UART_PARITY_ODD;
        case DEVICE_UART_PARITY_DISABLE:
        default:
            return UART_PARITY_DISABLE;
    }
}

static uart_stop_bits_t deviceUartToNativeStopBits(const enum DeviceUartStopBits stop_bits)
{
    switch (stop_bits)
    {
        case DEVICE_UART_STOP_BITS_2:
            return UART_STOP_BITS_2;
        case DEVICE_UART_STOP_BITS_1:
        default:
            return UART_STOP_BITS_1;
    }
}

static uart_hw_flowcontrol_t deviceUartToNativeFlowControl(const enum DeviceUartFlowControl flow_ctrl)
{
    return (flow_ctrl == DEVICE_UART_FLOWCTRL_ENABLE)
        ? UART_HW_FLOWCTRL_CTS_RTS
        : UART_HW_FLOWCTRL_DISABLE;
}

static uart_sclk_t deviceUartToNativeSourceClock(const enum DeviceUartSourceClock source_clock)
{
    if (source_clock == DEVICE_UART_SOURCE_CLOCK_APB)
    {
        return UART_SCLK_APB;
    }

#ifdef UART_SCLK_DEFAULT
    return UART_SCLK_DEFAULT;
#else
    return UART_SCLK_APB;
#endif
}

int device_uart_init(const struct UartAttribute *attr)
{
    uart_config_t native_config;
    uart_port_t native_port;

    if (NULL == attr)
    {
        return 1;
    }

    native_port = deviceUartToNativePort(attr->port_id);

    if (true == uart_is_driver_installed(native_port))
    {
        PLATFORM_LOGD(LOG_TAG, "Already init driver uart.");
        return 2;
    }

    native_config = (uart_config_t){
        .baud_rate = (int)attr->port_cfg.baud_rate,
        .data_bits = deviceUartToNativeDataBits(attr->port_cfg.data_bits),
        .parity = deviceUartToNativeParity(attr->port_cfg.parity),
        .stop_bits = deviceUartToNativeStopBits(attr->port_cfg.stop_bits),
        .flow_ctrl = deviceUartToNativeFlowControl(attr->port_cfg.flow_ctrl),
        .source_clk = deviceUartToNativeSourceClock(attr->port_cfg.source_clk),
        .rx_flow_ctrl_thresh = attr->port_cfg.rx_flow_ctrl_thresh,
    };

    if (ESP_OK != uart_param_config(native_port, &native_config))
    {
        PLATFORM_LOGD(LOG_TAG, "Failed to configure uart %d.", native_port);
        return 3;
    }

    if (ESP_OK != uart_set_pin(native_port,
                               attr->tx_pin,
                               attr->rx_pin,
                               attr->rts_pin,
                               attr->cts_pin))
    {
        PLATFORM_LOGD(LOG_TAG,
                      "Failed to set uart[%d] pin tx[%d] rx[%d].",
                      native_port,
                      attr->tx_pin,
                      attr->rx_pin);
        return 4;
    }

    if (ESP_OK != uart_driver_install(native_port,
                                      attr->rx_buf_size,
                                      attr->tx_buf_size,
                                      attr->drv_q_size,
                                      (QueueHandle_t *)attr->drv_q,
                                      attr->intr_alloc_flags))
    {
        PLATFORM_LOGD(LOG_TAG, "Failed to install uart[%d].", native_port);
        return 5;
    }

    return 0;
}

void device_uart_deinit(const struct UartAttribute *attr)
{
    uart_port_t native_port;

    if (NULL == attr)
    {
        return;
    }

    native_port = deviceUartToNativePort(attr->port_id);

    if (false == uart_is_driver_installed(native_port))
    {
        PLATFORM_LOGD(LOG_TAG, "Already deinit driver uart.");
        return;
    }

    (void)uart_driver_delete(native_port);
}

int device_uart_read(const struct UartAttribute *attr,
                     char *data,
                     const uint32_t data_len,
                     const uint32_t ticks_to_wait)
{
    if (NULL == attr)
    {
        return 0;
    }

    return uart_read_bytes(deviceUartToNativePort(attr->port_id), data, data_len, ticks_to_wait);
}

int device_uart_read_unblock(const struct UartAttribute *attr,
                             char *data,
                             const uint32_t data_len)
{
    return device_uart_read(attr, data, data_len, 0);
}
