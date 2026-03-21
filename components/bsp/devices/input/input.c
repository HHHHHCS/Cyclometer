#include "input/default.h"

int input_dev_init(const enum InputDevID dev_id)
{
    switch (dev_id)
    {
        case INPUT_DEV_0:
        {
            return input_default_init();
        }
        default:
        {
            return 1;
        }
    }
}

void input_dev_deinit(const enum InputDevID dev_id)
{
    switch (dev_id)
    {
        case INPUT_DEV_0:
        {
            input_default_deinit();
            break;
        }
        default:
        {
            break;
        }
    }
}

int input_dev_read_key_event(const enum InputDevID dev_id,
                             InputKeyEvent *event)
{
    switch (dev_id)
    {
        case INPUT_DEV_0:
        {
            return input_default_dequeue_key_event(event);
        }
        default:
        {
            return 1;
        }
    }
}

int input_dev_poll_key_event(const enum InputDevID dev_id,
                             InputKeyEvent *event)
{
    return input_dev_read_key_event(dev_id, event);
}
