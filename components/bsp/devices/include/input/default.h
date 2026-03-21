#pragma once

#include "input.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef INPUT_DEFAULT_XL9555_INT_GPIO
#define INPUT_DEFAULT_XL9555_INT_GPIO (-1)
#endif

int input_default_init(void);
void input_default_deinit(void);
/* Dequeues the next semantic key event already buffered by the worker path. */
int input_default_dequeue_key_event(InputKeyEvent *event);
/* Compatibility wrapper for older poll-shaped call sites. */
int input_default_poll_key_event(InputKeyEvent *event);

#ifdef __cplusplus
}
#endif
