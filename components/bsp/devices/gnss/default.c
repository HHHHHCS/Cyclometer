#include "gnss/gnss_cfg.h"

int gnss_default_init(void)
{
    return device_uart_init(get_gnss_uart_attr_by_id(GNSS_UART_ATTR_ID_DEFAULT));
}

void gnss_default_deinit(void)
{
    device_uart_deinit(get_gnss_uart_attr_by_id(GNSS_UART_ATTR_ID_DEFAULT));
}

int gnss_default_read_unblock(char *data, uint32_t data_len)
{
    return device_uart_read(get_gnss_uart_attr_by_id(GNSS_UART_ATTR_ID_DEFAULT),
                            data,
                            data_len,
                            1);
}
