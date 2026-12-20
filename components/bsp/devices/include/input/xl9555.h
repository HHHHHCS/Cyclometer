#pragma once

#include <stdint.h>

#include "drv_i2c.h"
#include "input.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ===========================================================================
 * XL9555 / PCA9555 16-bit IO-expander pin-access layer.
 *
 * Callers (the display driver and this file's key-input device) reach the
 * expander only through this API, so the raw I2C register map and the
 * read-modify-write discipline live in exactly one place and the shared
 * port-0 key direction word is never clobbered.
 *
 * Bit convention: bit index = port * 8 + pin, so P0.6 = bit 6, P1.0 = bit 8 and
 * P1.3 = bit 11. This matches the display's existing pin masks.
 *
 * Every direction/latch change is a read-modify-write of the shared register
 * pair, so pins owned by other callers stay untouched. */

/* Port-0 pins reserved for other owners and never driven as outputs or latched
 * by this layer: P0.0..P0.5 are the key-input driver's active-low keys and P0.7
 * is unassigned. xl9555_configure_output() and xl9555_write() refuse any of
 * these bits, so a caller can never turn a key pin into an output or clobber the
 * shared port-0 direction word. */
#define XL9555_PORT0_KEY_INPUT_MASK ((uint16_t)0x003Fu) /* P0.0..P0.5 keys */
#define XL9555_PORT0_RESERVED_MASK  ((uint16_t)0x00BFu) /* P0.0..P0.5 + P0.7 */

typedef struct Xl9555Handle Xl9555Handle_t;

/* Open (and refcount) the expander on the given bus/device address. The first
 * open initializes the underlying I2C device bus; a later open for the same
 * address is a shared reference. On success *out receives an opaque handle and
 * the call returns 0. */
int xl9555_open(const struct I2CAttribute *attr,
                uint8_t dev_addr,
                Xl9555Handle_t **out);

/* Release one reference. The last close deinitializes the I2C device bus. */
void xl9555_close(Xl9555Handle_t *h);

/* Direction read-modify-write: clear pin_mask bits -> outputs. Refuses any bit
 * in XL9555_PORT0_RESERVED_MASK (returns non-zero and changes nothing). */
int xl9555_configure_output(Xl9555Handle_t *h, uint16_t pin_mask);

/* Direction read-modify-write: set pin_mask bits -> inputs. */
int xl9555_configure_input(Xl9555Handle_t *h, uint16_t pin_mask);

/* Output-latch read-modify-write: new = (old | set_mask) & ~clear_mask. */
int xl9555_write(Xl9555Handle_t *h, uint16_t set_mask, uint16_t clear_mask);

/* Read the two input-port registers into *pin_levels. */
int xl9555_read(Xl9555Handle_t *h, uint16_t *pin_levels);

/* ===========================================================================
 * XL9555 key-input device.
 * =========================================================================== */

/* New-board XL9555 INT line: the expander's open-drain /INT output is wired
 * to SoC GPIO13 (IO13), so the input module arms a falling-edge GPIO
 * interrupt on that pin and the worker wakes on key-state changes. */
#ifndef INPUT_DEFAULT_XL9555_INT_PIN
#define INPUT_DEFAULT_XL9555_INT_PIN (13)
#endif

#ifndef INPUT_DEFAULT_XL9555_INT_GPIO
#define INPUT_DEFAULT_XL9555_INT_GPIO (13)
#endif

/* Authoritative new-board XL9555 port-0 key map. The physical bit order is
 * deliberately scrambled relative to the logical key index, so the scan is
 * driven from this table + get_input_key_attr_by_id() instead of deriving a
 * bit from the key index. */
typedef struct InputKeyAttribute
{
    enum InputKeyID key_id;
    uint16_t xl9555_port0_mask;
} InputKeyAttribute_t;

enum InputKeyAttributeID
{
    INPUT_KEY_ATTR_ID_0 = 0,
    INPUT_KEY_ATTR_ID_1,
    INPUT_KEY_ATTR_ID_2,
    INPUT_KEY_ATTR_ID_3,
    INPUT_KEY_ATTR_ID_4,
    INPUT_KEY_ATTR_ID_5,
    INPUT_KEY_ATTR_ID_MAX,
    INPUT_KEY_ATTR_ID_DEFAULT = INPUT_KEY_ATTR_ID_0,
};

const InputKeyAttribute_t *get_input_key_attr_by_id(
    enum InputKeyAttributeID idx);

/* Default board wiring for the key-input device (shared XL9555 on port 0). */
const struct I2CAttribute *xl9555_input_get_default_i2c_attr(void);
uint8_t xl9555_input_get_default_dev_addr(void);

/* Bring up the XL9555 key-input device on the given bus/device address: opens
 * the expander through the pin layer, configures the key pins as inputs, arms
 * the INT worker and starts the scan worker. */
int xl9555_input_init(const struct I2CAttribute *attr, uint8_t dev_addr);
void xl9555_input_deinit(void);
/* Dequeues the next semantic key event already buffered by the worker path. */
int xl9555_input_dequeue_key_event(InputKeyEvent *event);
/* Compatibility wrapper for older poll-shaped call sites. */
int xl9555_input_poll_key_event(InputKeyEvent *event);

#ifdef __cplusplus
}
#endif
