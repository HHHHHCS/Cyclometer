#include "input/default.h"

#include "input/xl9555.h"

/* Pure default input driver: it only wires the input_default_* API to the
 * concrete XL9555 key-input device using the default board config. There is no
 * expander register/bit/address knowledge here -- that lives in xl9555.c. */

int input_default_init(void)
{
    return xl9555_input_init(xl9555_input_get_default_i2c_attr(),
                             xl9555_input_get_default_dev_addr());
}

void input_default_deinit(void)
{
    xl9555_input_deinit();
}

int input_default_dequeue_key_event(InputKeyEvent *event)
{
    return xl9555_input_dequeue_key_event(event);
}

int input_default_poll_key_event(InputKeyEvent *event)
{
    return xl9555_input_poll_key_event(event);
}
