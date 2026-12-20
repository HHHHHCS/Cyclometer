#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum InputDevID
{
    INPUT_DEV_0 = 0,
    INPUT_DEV_ID_MAX,
};

enum InputKeyID
{
    INPUT_KEY_NONE = 0,
    INPUT_KEY_0,
    INPUT_KEY_1,
    INPUT_KEY_2,
    INPUT_KEY_3,
    INPUT_KEY_4,
    INPUT_KEY_5,
};

enum InputKeyEventType
{
    INPUT_KEY_EVENT_NONE = 0,
    INPUT_KEY_EVENT_PRESS,
    INPUT_KEY_EVENT_SHORT_PRESS,
    INPUT_KEY_EVENT_LONG_PRESS,
};

typedef struct InputKeyEvent
{
    enum InputKeyID key_id;
    enum InputKeyEventType event_type;
    uint32_t duration_ms;
} InputKeyEvent;

int input_dev_init(enum InputDevID dev_id);
void input_dev_deinit(enum InputDevID dev_id);
/* Reads the next driver-buffered semantic key event without owning scan cadence. */
int input_dev_read_key_event(enum InputDevID dev_id,
                             InputKeyEvent *event);
/* Compatibility wrapper for older poll-shaped call sites. */
int input_dev_poll_key_event(enum InputDevID dev_id,
                             InputKeyEvent *event);

#ifdef __cplusplus
}
#endif
