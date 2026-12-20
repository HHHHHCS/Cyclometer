#include <stddef.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_err.h"

#include "drv_i2c.h"

#include "input/xl9555.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("xl9555")
#endif

/* Field diagnostics are enabled by default for bring-up. Override with
 * -DXL9555_INPUT_FIELD_DIAGNOSTICS=0 in a release build if required. */
#ifndef XL9555_INPUT_FIELD_DIAGNOSTICS
#define XL9555_INPUT_FIELD_DIAGNOSTICS 1
#endif

/* ===========================================================================
 * XL9555 / PCA9555 pin-access layer
 * ===========================================================================
 *
 * XL9555 / PCA9555 register map. Only the register bases actually used by this
 * layer are named here; every access is a 16-bit register pair starting at the
 * port-0 register (reg, reg+1 = port 0, port 1). */
enum
{
    XL9555_REG_INPUT_PORT0 = 0,
    XL9555_REG_OUTPUT_PORT0 = 2,
    XL9555_REG_CONFIG_PORT0 = 6,
};

struct Xl9555Handle
{
    const struct I2CAttribute *attr;
    uint8_t dev_addr;
};

/* The expander is a single device on a single bus, so the layer keeps one
 * shared handle and refcounts it instead of heap-allocating per open. */
static struct Xl9555Handle g_xl9555_handle = {0};
static uint8_t g_xl9555_ref_count = 0;

/* Read the 16-bit register pair starting at reg (reg = port 0, reg+1 = port 1). */
static int xl9555ReadRegs16(Xl9555Handle_t *h, const uint8_t reg, uint16_t *value)
{
    uint8_t bytes[2] = {0};

    if (h == NULL || value == NULL)
    {
        return 1;
    }

    if (device_i2c_write_read(h->attr,
                              h->dev_addr,
                              &reg,
                              1,
                              bytes,
                              sizeof(bytes))
        != 0)
    {
        return 2;
    }

    *value = (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
    return 0;
}

/* Write the 16-bit register pair starting at reg (reg = port 0, reg+1 = port 1). */
static int xl9555WriteRegs16(Xl9555Handle_t *h,
                             const uint8_t reg,
                             const uint16_t value)
{
    const uint8_t bytes[3] = {
        reg,
        (uint8_t)(value & 0xFFu),
        (uint8_t)((value >> 8) & 0xFFu),
    };

    if (h == NULL)
    {
        return 1;
    }

    if (device_i2c_write(h->attr, h->dev_addr, bytes, sizeof(bytes)) != 0)
    {
        return 2;
    }

    return 0;
}

int xl9555_open(const struct I2CAttribute *attr,
                const uint8_t dev_addr,
                Xl9555Handle_t **out)
{
    if (attr == NULL || out == NULL)
    {
        return 1;
    }

    if (g_xl9555_ref_count == 0)
    {
        const int init_ret = device_i2c_init(attr);

        /* 0 = bus brought up, 2 = already initialized with the same config. */
        if (init_ret != 0 && init_ret != 2)
        {
            PLATFORM_LOGE(LOG_TAG, "Failed to init i2c bus for xl9555 ret=%d.", init_ret);
            return 2;
        }

        g_xl9555_handle.attr = attr;
        g_xl9555_handle.dev_addr = dev_addr;
        PLATFORM_LOGI(LOG_TAG,
                      "xl9555 opened addr=0x%02x (first reference).",
                      (unsigned int)dev_addr);
    }
    else if (g_xl9555_handle.dev_addr != dev_addr)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "xl9555 already open at addr=0x%02x, refusing addr=0x%02x.",
                      (unsigned int)g_xl9555_handle.dev_addr,
                      (unsigned int)dev_addr);
        return 3;
    }

    g_xl9555_ref_count++;
    *out = &g_xl9555_handle;
    return 0;
}

void xl9555_close(Xl9555Handle_t *h)
{
    if (h == NULL || h != &g_xl9555_handle || g_xl9555_ref_count == 0)
    {
        return;
    }

    g_xl9555_ref_count--;
    if (g_xl9555_ref_count == 0)
    {
        device_i2c_deinit(g_xl9555_handle.attr);
        PLATFORM_LOGI(LOG_TAG, "xl9555 closed (last reference).");
    }
}

/* Shared direction read-modify-write. as_output=1 clears the mask bits (output);
 * as_output=0 sets them (input). */
static int xl9555SetDirection(Xl9555Handle_t *h,
                              const uint16_t pin_mask,
                              const int as_output)
{
    uint16_t config = 0;
    uint16_t next;

    if (h == NULL || pin_mask == 0)
    {
        return 1;
    }

    /* The key-input pins (and the unassigned P0.7) must never become outputs. */
    if (as_output != 0 && (pin_mask & XL9555_PORT0_RESERVED_MASK) != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Refusing output direction on reserved port-0 pins mask=0x%04x reserved=0x%04x.",
                      (unsigned int)pin_mask,
                      (unsigned int)XL9555_PORT0_RESERVED_MASK);
        return 3;
    }

    if (xl9555ReadRegs16(h, XL9555_REG_CONFIG_PORT0, &config) != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to read xl9555 direction regs.");
        return 2;
    }

    next = (as_output != 0) ? (uint16_t)(config & (uint16_t)~pin_mask)
                            : (uint16_t)(config | pin_mask);

    if (next == config)
    {
        return 0;
    }

    if (xl9555WriteRegs16(h, XL9555_REG_CONFIG_PORT0, next) != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to write xl9555 direction regs.");
        return 2;
    }

    PLATFORM_LOGI(LOG_TAG,
                  "direction RMW mask=0x%04x as_output=%d reg6/7 0x%04x->0x%04x (reserved 0x%04x preserved).",
                  (unsigned int)pin_mask,
                  as_output,
                  (unsigned int)config,
                  (unsigned int)next,
                  (unsigned int)XL9555_PORT0_RESERVED_MASK);
    return 0;
}

int xl9555_configure_output(Xl9555Handle_t *h, const uint16_t pin_mask)
{
    return xl9555SetDirection(h, pin_mask, 1);
}

int xl9555_configure_input(Xl9555Handle_t *h, const uint16_t pin_mask)
{
    return xl9555SetDirection(h, pin_mask, 0);
}

int xl9555_write(Xl9555Handle_t *h,
                 const uint16_t set_mask,
                 const uint16_t clear_mask)
{
    uint16_t current = 0;
    uint16_t next;

    if (h == NULL)
    {
        return 1;
    }

    if ((set_mask & clear_mask) != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Refusing contradictory latch update set=0x%04x clear=0x%04x.",
                      (unsigned int)set_mask,
                      (unsigned int)clear_mask);
        return 1;
    }

    /* Never touch the key-input pins or the unassigned P0.7 latch bits. */
    if (((set_mask | clear_mask) & XL9555_PORT0_RESERVED_MASK) != 0)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Refusing latch update on reserved port-0 pins set=0x%04x clear=0x%04x reserved=0x%04x.",
                      (unsigned int)set_mask,
                      (unsigned int)clear_mask,
                      (unsigned int)XL9555_PORT0_RESERVED_MASK);
        return 3;
    }

    if (xl9555ReadRegs16(h, XL9555_REG_OUTPUT_PORT0, &current) != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to read xl9555 output regs.");
        return 2;
    }

    next = (uint16_t)((current | set_mask) & (uint16_t)~clear_mask);

    if (next == current)
    {
        return 0;
    }

    if (xl9555WriteRegs16(h, XL9555_REG_OUTPUT_PORT0, next) != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to write xl9555 output regs.");
        return 2;
    }

    return 0;
}

int xl9555_read(Xl9555Handle_t *h, uint16_t *pin_levels)
{
    if (h == NULL || pin_levels == NULL)
    {
        return 1;
    }

    return xl9555ReadRegs16(h, XL9555_REG_INPUT_PORT0, pin_levels);
}

/* ===========================================================================
 * XL9555 key-input device
 * ===========================================================================
 *
 * The key device reaches the expander only through the pin layer above
 * (xl9555_open + xl9555_configure_input + xl9555_read) instead of doing its own
 * raw device_i2c_write/read of the input/config registers, so the shared
 * port-0 direction word can never be clobbered by a duplicated full-register
 * payload write. */

enum
{
    XL9555_INPUT_DEFAULT_ADDR = 0x20,

    KEY_SCAN_INTERVAL_MS = 20,
    KEY_INT_WAIT_TIMEOUT_MS = 100,
    KEY_LONG_PRESS_MS = 900,
    KEY_SCAN_WARN_INTERVAL_MS = 5000,
    KEY_QUEUE_SIZE = 8,
    KEY_WORKER_STACK_SIZE = 3072,
    KEY_WORKER_PRIORITY = 5,
    KEY_WORKER_STOP_WAIT_MS = 200,
};

static const struct I2CAttribute g_input_i2c_attr = {
    .port_id = DEVICE_I2C_PORT_0,
    .port_cfg = {
        .mode = DEVICE_I2C_MODE_MASTER,
        .sda_pin = 12,
        .scl_pin = 11,
        .sda_pullup_en = 1,
        .scl_pullup_en = 1,
        .clk_speed_hz = 400000,
        .clk_flags = 0,
    },
    .rx_buf_size = 0,
    .tx_buf_size = 0,
    .intr_alloc_flags = 0,
    .ticks_to_wait = 50,
};

const struct I2CAttribute *xl9555_input_get_default_i2c_attr(void)
{
    return &g_input_i2c_attr;
}

uint8_t xl9555_input_get_default_dev_addr(void)
{
    return (uint8_t)XL9555_INPUT_DEFAULT_ADDR;
}

/* New-board XL9555 port-0 key map (authoritative board map):
 *   P00 KEY3, P01 KEY4, P02 KEY5, P03 KEY2, P04 KEY1, P05 KEY0.
 * Keys are active-low inputs. The table order is the logical key index used
 * by the scan state (bit position), while xl9555_port0_mask is the physical
 * expander bit, so the scrambled P00..P05 order stays explicit here. */
static const InputKeyAttribute_t g_input_key_attr_list[] = {
    { .key_id = INPUT_KEY_0, .xl9555_port0_mask = (uint16_t)(1u << 5) },
    { .key_id = INPUT_KEY_1, .xl9555_port0_mask = (uint16_t)(1u << 4) },
    { .key_id = INPUT_KEY_2, .xl9555_port0_mask = (uint16_t)(1u << 3) },
    { .key_id = INPUT_KEY_3, .xl9555_port0_mask = (uint16_t)(1u << 0) },
    { .key_id = INPUT_KEY_4, .xl9555_port0_mask = (uint16_t)(1u << 1) },
    { .key_id = INPUT_KEY_5, .xl9555_port0_mask = (uint16_t)(1u << 2) },
};

static const size_t g_input_key_attr_num =
    sizeof(g_input_key_attr_list) / sizeof(InputKeyAttribute_t);

const InputKeyAttribute_t *get_input_key_attr_by_id(
    const enum InputKeyAttributeID idx)
{
    if (idx >= g_input_key_attr_num)
    {
        return NULL;
    }

    return &g_input_key_attr_list[idx];
}

/* Port-0 direction mask for the key pins (1 = input). Derived from the key map
 * so it stays in sync with the table above; the pin layer applies it with a
 * read-modify-write of the shared direction word. */
static uint16_t inputXl9555Port0KeyMask(void)
{
    uint16_t mask = 0;
    uint8_t key_index;

    for (key_index = 0; key_index < INPUT_KEY_ATTR_ID_MAX; ++key_index)
    {
        const InputKeyAttribute_t *attr =
            get_input_key_attr_by_id((enum InputKeyAttributeID)key_index);

        if (attr != NULL)
        {
            mask |= attr->xl9555_port0_mask;
        }
    }

    return mask;
}

struct InputState
{
    uint8_t initialized;
    uint8_t key_queue_head;
    uint8_t key_queue_tail;
    uint8_t key_queue_count;
    uint8_t key_pressed_mask;
    uint8_t int_enabled;
    uint8_t isr_handler_installed;
    uint8_t worker_stop_requested;

    TaskHandle_t worker_task;
    Xl9555Handle_t *handle;
    InputKeyEvent key_queue[KEY_QUEUE_SIZE];
    uint64_t key_press_start_ms[INPUT_KEY_ATTR_ID_MAX];
    uint64_t last_scan_ms;
    uint64_t last_scan_warn_ms;
    int last_scan_warn_code;
    uint8_t scan_warn_ever;
    int last_scan_read_ret;
#if XL9555_INPUT_FIELD_DIAGNOSTICS
    uint16_t diag_last_raw_key_mask;
    uint8_t diag_last_physical_pressed_mask;
    uint8_t diag_last_logical_pressed_mask;
    uint8_t diag_seen;
#endif
};

static struct InputState g_input_state = {0};
static portMUX_TYPE g_input_queue_lock = portMUX_INITIALIZER_UNLOCKED;

static uint64_t inputNowMs(void)
{
    return (uint64_t)(platformTimeNowUs() / 1000);
}

/* Keep the scan-failure diagnostic but stop the 100 ms console spam: log the
 * first failure, any change of failure cause, and then at most once per
 * KEY_SCAN_WARN_INTERVAL_MS while the same cause persists. */
static uint8_t inputShouldLogScanFailure(const int code)
{
    const uint64_t now_ms = inputNowMs();

    if (g_input_state.scan_warn_ever == 0
        || code != g_input_state.last_scan_warn_code
        || now_ms < g_input_state.last_scan_warn_ms
        || (now_ms - g_input_state.last_scan_warn_ms) >= KEY_SCAN_WARN_INTERVAL_MS)
    {
        g_input_state.scan_warn_ever = 1;
        g_input_state.last_scan_warn_code = code;
        g_input_state.last_scan_warn_ms = now_ms;
        return 1;
    }

    return 0;
}

static void inputSetNoEvent(InputKeyEvent *event)
{
    if (event == NULL)
    {
        return;
    }

    event->key_id = INPUT_KEY_NONE;
    event->event_type = INPUT_KEY_EVENT_NONE;
    event->duration_ms = 0;
}

static int inputQueuePush(const InputKeyEvent *event)
{
    if (event == NULL)
    {
        return 1;
    }

    portENTER_CRITICAL(&g_input_queue_lock);

    if (g_input_state.key_queue_count >= KEY_QUEUE_SIZE)
    {
        const uint8_t queue_head = g_input_state.key_queue_head;
        const uint8_t queue_tail = g_input_state.key_queue_tail;
        const uint8_t queue_count = g_input_state.key_queue_count;

        portEXIT_CRITICAL(&g_input_queue_lock);
#if XL9555_INPUT_FIELD_DIAGNOSTICS
        PLATFORM_LOGW(LOG_TAG,
                      "XL9555 key diag: queue-full drop key=%d type=%d duration_ms=%u head=%u tail=%u count=%u size=%u.",
                      (int)event->key_id,
                      (int)event->event_type,
                      (unsigned int)event->duration_ms,
                      (unsigned int)queue_head,
                      (unsigned int)queue_tail,
                      (unsigned int)queue_count,
                      (unsigned int)KEY_QUEUE_SIZE);
#endif
        return 2;
    }

    g_input_state.key_queue[g_input_state.key_queue_tail] = *event;
    g_input_state.key_queue_tail =
        (uint8_t)((g_input_state.key_queue_tail + 1) % KEY_QUEUE_SIZE);
    g_input_state.key_queue_count++;

    portEXIT_CRITICAL(&g_input_queue_lock);
    return 0;
}

static int inputQueuePop(InputKeyEvent *event)
{
    if (event == NULL)
    {
        return 1;
    }

    portENTER_CRITICAL(&g_input_queue_lock);

    if (g_input_state.key_queue_count == 0)
    {
        portEXIT_CRITICAL(&g_input_queue_lock);
        inputSetNoEvent(event);
        return 0;
    }

    *event = g_input_state.key_queue[g_input_state.key_queue_head];
    g_input_state.key_queue_head =
        (uint8_t)((g_input_state.key_queue_head + 1) % KEY_QUEUE_SIZE);
    g_input_state.key_queue_count--;

    portEXIT_CRITICAL(&g_input_queue_lock);
    return 0;
}

static uint8_t inputConvertToPressedMask(const uint16_t xl9555_input)
{
    uint8_t key_mask = 0;
    uint8_t key_index;

    for (key_index = 0; key_index < INPUT_KEY_ATTR_ID_MAX; ++key_index)
    {
        const InputKeyAttribute_t *attr =
            get_input_key_attr_by_id((enum InputKeyAttributeID)key_index);

        if (attr != NULL
            && (xl9555_input & attr->xl9555_port0_mask) == 0)
        {
            key_mask |= (uint8_t)(1u << key_index);
        }
    }

    return key_mask;
}

static enum InputKeyID inputKeyIdByIndex(const uint8_t key_index)
{
    const InputKeyAttribute_t *attr =
        get_input_key_attr_by_id((enum InputKeyAttributeID)key_index);

    return attr != NULL ? attr->key_id : INPUT_KEY_NONE;
}

static void inputUpdatePressedState(const uint8_t current_pressed_mask,
                                    const uint64_t now_ms,
                                    const uint8_t emit_events)
{
    uint8_t key_index;

    for (key_index = 0; key_index < INPUT_KEY_ATTR_ID_MAX; ++key_index)
    {
        const uint8_t key_bit = (uint8_t)(1u << key_index);
        const uint8_t was_pressed = (g_input_state.key_pressed_mask & key_bit) != 0;
        const uint8_t is_pressed = (current_pressed_mask & key_bit) != 0;
        const enum InputKeyID key_id = inputKeyIdByIndex(key_index);

        if (!was_pressed && is_pressed)
        {
            g_input_state.key_press_start_ms[key_index] = now_ms;

            if (emit_events && key_id != INPUT_KEY_NONE)
            {
                const InputKeyEvent event = {
                    .key_id = key_id,
                    .event_type = INPUT_KEY_EVENT_PRESS,
                    .duration_ms = 0,
                };

                (void)inputQueuePush(&event);
            }

            continue;
        }

        if (was_pressed && !is_pressed)
        {
            const uint64_t start_ms = g_input_state.key_press_start_ms[key_index];
            const uint64_t duration_ms = (now_ms >= start_ms) ? (now_ms - start_ms) : 0;

            if (emit_events && key_id != INPUT_KEY_NONE)
            {
                const InputKeyEvent event = {
                    .key_id = key_id,
                    .event_type = duration_ms >= KEY_LONG_PRESS_MS
                        ? INPUT_KEY_EVENT_LONG_PRESS
                        : INPUT_KEY_EVENT_SHORT_PRESS,
                    .duration_ms = (uint32_t)duration_ms,
                };

                (void)inputQueuePush(&event);
            }

            g_input_state.key_press_start_ms[key_index] = 0;
        }
    }

    g_input_state.key_pressed_mask = current_pressed_mask;
}

#if XL9555_INPUT_FIELD_DIAGNOSTICS
static void inputLogInitReadback(void)
{
    uint16_t direction = 0;
    uint16_t input = 0;
    const int direction_ret = xl9555ReadRegs16(
        g_input_state.handle, XL9555_REG_CONFIG_PORT0, &direction);
    const int input_ret = xl9555ReadRegs16(
        g_input_state.handle, XL9555_REG_INPUT_PORT0, &input);

    if (direction_ret != 0 || input_ret != 0)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "XL9555 key diag: init readback failed op=%s ret=%d.",
                      direction_ret != 0 ? "direction_readback" : "input_readback",
                      direction_ret != 0 ? direction_ret : input_ret);
        return;
    }

    g_input_state.diag_last_raw_key_mask =
        (uint16_t)(input & XL9555_PORT0_KEY_INPUT_MASK);
    g_input_state.diag_last_physical_pressed_mask =
        (uint8_t)(~g_input_state.diag_last_raw_key_mask
                  & XL9555_PORT0_KEY_INPUT_MASK);
    g_input_state.diag_last_logical_pressed_mask =
        inputConvertToPressedMask(input);
    g_input_state.diag_seen = 1;

    PLATFORM_LOGI(LOG_TAG,
                  "XL9555 key diag: init direction=0x%04x input=0x%04x p0=0x%02x p1=0x%02x.",
                  (unsigned int)direction,
                  (unsigned int)input,
                  (unsigned int)(input & 0xFFu),
                  (unsigned int)((input >> 8) & 0xFFu));
}

static void inputLogKeyTransition(const uint16_t raw_input,
                                  const uint8_t physical_pressed_mask,
                                  const uint8_t logical_pressed_mask)
{
    const uint16_t raw_key_mask =
        (uint16_t)(raw_input & XL9555_PORT0_KEY_INPUT_MASK);

    if (g_input_state.diag_seen != 0
        && raw_key_mask == g_input_state.diag_last_raw_key_mask
        && physical_pressed_mask == g_input_state.diag_last_physical_pressed_mask
        && logical_pressed_mask == g_input_state.diag_last_logical_pressed_mask)
    {
        return;
    }

    PLATFORM_LOGI(LOG_TAG,
                  "XL9555 key diag: transition raw=0x%04x pressed=0x%02x logical=0x%02x "
                  "pins=P00=%u,P01=%u,P02=%u,P03=%u,P04=%u,P05=%u.",
                  (unsigned int)raw_input,
                  (unsigned int)physical_pressed_mask,
                  (unsigned int)logical_pressed_mask,
                  (unsigned int)((raw_input >> 0) & 1u),
                  (unsigned int)((raw_input >> 1) & 1u),
                  (unsigned int)((raw_input >> 2) & 1u),
                  (unsigned int)((raw_input >> 3) & 1u),
                  (unsigned int)((raw_input >> 4) & 1u),
                  (unsigned int)((raw_input >> 5) & 1u));

    g_input_state.diag_last_raw_key_mask = raw_key_mask;
    g_input_state.diag_last_physical_pressed_mask = physical_pressed_mask;
    g_input_state.diag_last_logical_pressed_mask = logical_pressed_mask;
    g_input_state.diag_seen = 1;
}
#endif

static int inputScanKeys(const uint8_t emit_events)
{
    uint16_t xl9555_input = 0;

    if (g_input_state.handle == NULL)
    {
        g_input_state.last_scan_read_ret = -1;
        return 1;
    }

    const int read_ret = xl9555_read(g_input_state.handle, &xl9555_input);
    g_input_state.last_scan_read_ret = read_ret;

    if (read_ret != 0)
    {
        return 1;
    }

    const uint64_t now_ms = inputNowMs();
    const uint8_t current_pressed_mask = inputConvertToPressedMask(xl9555_input);
#if XL9555_INPUT_FIELD_DIAGNOSTICS
    const uint16_t raw_key_mask =
        (uint16_t)(xl9555_input & XL9555_PORT0_KEY_INPUT_MASK);
    const uint8_t physical_pressed_mask =
        (uint8_t)(~raw_key_mask & XL9555_PORT0_KEY_INPUT_MASK);

    inputLogKeyTransition(xl9555_input, physical_pressed_mask, current_pressed_mask);
#endif

    inputUpdatePressedState(current_pressed_mask, now_ms, emit_events);
    g_input_state.last_scan_ms = now_ms;
    return 0;
}

static uint8_t inputShouldUseTimedWorker(void)
{
    if (g_input_state.int_enabled == 0)
    {
        return 1;
    }

    return g_input_state.key_pressed_mask != 0 ? 1 : 0;
}

static void inputDelayUntilNextScanWindow(void)
{
    const uint64_t now_ms = inputNowMs();

    if (now_ms < g_input_state.last_scan_ms)
    {
        g_input_state.last_scan_ms = now_ms;
        return;
    }

    const uint64_t elapsed_ms = now_ms - g_input_state.last_scan_ms;

    if (elapsed_ms < KEY_SCAN_INTERVAL_MS)
    {
        platformDelayMs((uint32_t)(KEY_SCAN_INTERVAL_MS - elapsed_ms));
    }
}

static uint8_t inputWorkerStopRequested(void)
{
    return g_input_state.worker_stop_requested != 0;
}

#if INPUT_DEFAULT_XL9555_INT_GPIO >= 0
static void IRAM_ATTR inputDefaultIntIsr(void *arg)
{
    BaseType_t high_task_woken = pdFALSE;
    const TaskHandle_t worker_task = g_input_state.worker_task;

    (void)arg;

    if (worker_task != NULL)
    {
        vTaskNotifyGiveFromISR(worker_task, &high_task_woken);
    }

    if (high_task_woken == pdTRUE)
    {
        portYIELD_FROM_ISR();
    }
}
#endif

static int inputDefaultSetupInterrupt(void)
{
#if INPUT_DEFAULT_XL9555_INT_GPIO >= 0
    const gpio_num_t int_gpio = (gpio_num_t)INPUT_DEFAULT_XL9555_INT_GPIO;
    const gpio_config_t gpio_cfg = {
        .pin_bit_mask = (1ULL << int_gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };

    esp_err_t err = gpio_config(&gpio_cfg);

    if (err != ESP_OK)
    {
        return 1;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        return 2;
    }

    err = gpio_isr_handler_add(int_gpio, inputDefaultIntIsr, NULL);
    if (err != ESP_OK)
    {
        return 3;
    }

    err = gpio_intr_enable(int_gpio);
    if (err != ESP_OK)
    {
        (void)gpio_isr_handler_remove(int_gpio);
        return 4;
    }

    g_input_state.isr_handler_installed = 1;
    g_input_state.int_enabled = 1;
    return 0;
#else
    return 1;
#endif
}

static void inputDefaultTeardownInterrupt(void)
{
#if INPUT_DEFAULT_XL9555_INT_GPIO >= 0
    if (g_input_state.isr_handler_installed != 0)
    {
        const gpio_num_t int_gpio = (gpio_num_t)INPUT_DEFAULT_XL9555_INT_GPIO;

        (void)gpio_intr_disable(int_gpio);
        (void)gpio_isr_handler_remove(int_gpio);
    }
#endif

    g_input_state.isr_handler_installed = 0;
    g_input_state.int_enabled = 0;
}

static void inputDefaultWorkerTask(void *arg)
{
    (void)arg;

    (void)inputScanKeys(0);

    while (!inputWorkerStopRequested())
    {
        if (inputShouldUseTimedWorker() == 0)
        {
            /* Bounded wait: the INT line is not hardware-verified on this
             * board, so a missing or stuck XL9555 INT must not block the
             * worker forever. A notification keeps the press-driven fast
             * path (20 ms debounce), a timeout degrades to a periodic poll.
             * Reading the input port also clears the latched INT
             * (XL9555 DS section 9.5), so a stuck INT recovers on the next poll. */
            /* Keep the INT wake path, but bound idle polling to one scan
             * window. A notification still waits for debounce; a timeout
             * scans at the same nominal cadence instead of waiting 100 ms. */
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(KEY_SCAN_INTERVAL_MS));

            if (inputWorkerStopRequested())
            {
                break;
            }

            inputDelayUntilNextScanWindow();
            if (inputWorkerStopRequested())
            {
                break;
            }

            const int scan_ret = inputScanKeys(1);
            if (scan_ret != 0 && inputShouldLogScanFailure(scan_ret) != 0)
            {
                PLATFORM_LOGW(LOG_TAG,
                              "Failed to scan xl9555 input (code=%d op=input_read read_ret=%d), will retry on next poll.",
                              scan_ret,
                              g_input_state.last_scan_read_ret);
            }

            continue;
        }

        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(KEY_SCAN_INTERVAL_MS));
        if (inputWorkerStopRequested())
        {
            break;
        }

        inputDelayUntilNextScanWindow();
        if (inputWorkerStopRequested())
        {
            break;
        }

        const int scan_ret = inputScanKeys(1);
        if (scan_ret != 0 && inputShouldLogScanFailure(scan_ret) != 0)
        {
            PLATFORM_LOGW(LOG_TAG,
                          "Failed to scan xl9555 input (code=%d op=input_read read_ret=%d), will retry on next poll.",
                          scan_ret,
                          g_input_state.last_scan_read_ret);
        }
    }

    g_input_state.worker_task = NULL;
    vTaskDelete(NULL);
}

static int inputDefaultStartWorker(void)
{
    if (xTaskCreate(inputDefaultWorkerTask,
                    "input_key",
                    KEY_WORKER_STACK_SIZE,
                    NULL,
                    KEY_WORKER_PRIORITY,
                    &g_input_state.worker_task)
        != pdPASS)
    {
        g_input_state.worker_task = NULL;
        return 1;
    }

    return 0;
}

static void inputDefaultStopWorker(void)
{
    TaskHandle_t worker_task = g_input_state.worker_task;
    const uint64_t stop_deadline_ms = inputNowMs() + KEY_WORKER_STOP_WAIT_MS;

    if (worker_task == NULL)
    {
        return;
    }

    g_input_state.worker_stop_requested = 1;
    xTaskNotifyGive(worker_task);

    while (g_input_state.worker_task != NULL)
    {
        if (inputNowMs() >= stop_deadline_ms)
        {
            break;
        }

        platformDelayMs(KEY_SCAN_INTERVAL_MS);
    }

    worker_task = g_input_state.worker_task;
    if (worker_task != NULL)
    {
        vTaskDelete(worker_task);
        g_input_state.worker_task = NULL;
    }
}

int xl9555_input_init(const struct I2CAttribute *attr, const uint8_t dev_addr)
{
    Xl9555Handle_t *handle = NULL;
    int open_ret;

    if (g_input_state.initialized)
    {
        return 0;
    }

    if (attr == NULL)
    {
        return 1;
    }

    open_ret = xl9555_open(attr, dev_addr, &handle);
    if (open_ret != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to open xl9555 expander for key input ret=%d.", open_ret);
        return 1;
    }

    (void)memset(&g_input_state, 0, sizeof(g_input_state));
    g_input_state.handle = handle;
    g_input_state.last_scan_ms = inputNowMs();

    if (xl9555_configure_input(handle, inputXl9555Port0KeyMask()) != 0)
    {
        PLATFORM_LOGW(LOG_TAG, "Failed to configure xl9555 key input pins.");
    }

    if (inputDefaultSetupInterrupt() != 0)
    {
#if INPUT_DEFAULT_XL9555_INT_GPIO >= 0
        PLATFORM_LOGW(LOG_TAG,
                      "XL9555 INT unavailable on gpio=%d, falling back to timed worker.",
                      INPUT_DEFAULT_XL9555_INT_GPIO);
#endif
    }

#if XL9555_INPUT_FIELD_DIAGNOSTICS
    inputLogInitReadback();
#endif

    if (inputDefaultStartWorker() != 0)
    {
        inputDefaultTeardownInterrupt();
        xl9555_close(handle);
        (void)memset(&g_input_state, 0, sizeof(g_input_state));
        PLATFORM_LOGE(LOG_TAG, "Failed to start key worker.");
        return 1;
    }

    g_input_state.initialized = 1;
    PLATFORM_LOGI(LOG_TAG,
                  "XL9555 key input initialized (%s).",
                  g_input_state.int_enabled != 0 ? "interrupt worker" : "timed worker");
    return 0;
}

void xl9555_input_deinit(void)
{
    Xl9555Handle_t *handle;

    if (!g_input_state.initialized)
    {
        return;
    }

    handle = g_input_state.handle;
    inputDefaultTeardownInterrupt();
    inputDefaultStopWorker();

    if (handle != NULL)
    {
        xl9555_close(handle);
    }

    (void)memset(&g_input_state, 0, sizeof(g_input_state));
    PLATFORM_LOGI(LOG_TAG, "XL9555 key input deinitialized.");
}

int xl9555_input_dequeue_key_event(InputKeyEvent *event)
{
    if (event == NULL)
    {
        return 1;
    }

    if (!g_input_state.initialized)
    {
        inputSetNoEvent(event);
        return 2;
    }

    return inputQueuePop(event);
}

int xl9555_input_poll_key_event(InputKeyEvent *event)
{
    return xl9555_input_dequeue_key_event(event);
}
