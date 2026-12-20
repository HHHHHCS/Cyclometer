#include <stddef.h>
#include <stdint.h>

#include "drv_uart.h"
#include "gnss/gnss_cfg.h"
#include "sensors.h"

int gnss_default_init(void)
{
    return device_uart_init(&get_gnss_attr_by_id(GNSS_ATTR_ID_DEFAULT)->uart_attr);
}

void gnss_default_deinit(void)
{
    device_uart_deinit(&get_gnss_attr_by_id(GNSS_ATTR_ID_DEFAULT)->uart_attr);
}

int gnss_default_read_unblock(char *data, uint32_t data_len)
{
    return device_uart_read(&get_gnss_attr_by_id(GNSS_ATTR_ID_DEFAULT)->uart_attr,
                            data,
                            data_len,
                            1);
}

void gnss_dev_get_uart_pins(int *const tx_pin, int *const rx_pin)
{
    const GNSSAttribute_t *const attr = get_gnss_attr_by_id(GNSS_ATTR_ID_DEFAULT);

    if (tx_pin != NULL)
    {
        *tx_pin = (attr != NULL) ? attr->uart_attr.tx_pin : -1;
    }

    if (rx_pin != NULL)
    {
        *rx_pin = (attr != NULL) ? attr->uart_attr.rx_pin : -1;
    }
}
