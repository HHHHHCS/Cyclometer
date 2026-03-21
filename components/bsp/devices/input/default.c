#include <stddef.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_err.h"

#include "drv_i2c.h"

#include "input/default.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("input_key")
#endif

enum
{
    XL9555_ADDR = 0x20,
    XL9555_INPUT_PORT0_REG = 0,
    XL9555_CONFIG_PORT0_REG = 6,

    KEY_SCAN_INTERVAL_MS = 20,
    KEY_LONG_PRESS_MS = 900,
    KEY_QUEUE_SIZE = 8,
    KEY_WORKER_STACK_SIZE = 3072,
    KEY_WORKER_PRIORITY = 5,
    KEY_WORKER_STOP_WAIT_MS = 200,

    XL9555_KEY0_IO = 0x8000,
    XL9555_KEY1_IO = 0x4000,
    XL9555_KEY2_IO = 0x2000,
    XL9555_KEY3_IO = 0x1000,
};

static const struct I2CAttribute g_input_i2c_attr = {
    .port_id = DEVICE_I2C_PORT_0,
    .port_cfg = {
        .mode = DEVICE_I2C_MODE_MASTER,
        .sda_pin = 41,
        .scl_pin = 42,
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
    InputKeyEvent key_queue[KEY_QUEUE_SIZE];
    uint64_t key_press_start_ms[4];
    uint64_t last_scan_ms;
};

static struct InputState g_input_state = {0};
static portMUX_TYPE g_input_queue_lock = portMUX_INITIALIZER_UNLOCKED;

static uint64_t inputNowMs(void)
{
    return (uint64_t)(platformTimeNowUs() / 1000);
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
        portEXIT_CRITICAL(&g_input_queue_lock);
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

static int inputReadXL9555Input(uint16_t *value)
{
    const uint8_t reg_addr = XL9555_INPUT_PORT0_REG;
    uint8_t reg_data[2] = {0};

    if (value == NULL)
    {
        return 1;
    }

    if (device_i2c_write_read(&g_input_i2c_attr,
                              XL9555_ADDR,
                              &reg_addr,
                              sizeof(reg_addr),
                              reg_data,
                              sizeof(reg_data))
        != 0)
    {
        return 2;
    }

    *value = (uint16_t)(((uint16_t)reg_data[1] << 8) | reg_data[0]);
    return 0;
}

static uint8_t inputConvertToPressedMask(const uint16_t xl9555_input)
{
    uint8_t key_mask = 0;

    if ((xl9555_input & XL9555_KEY0_IO) == 0)
    {
        key_mask |= (1u << 0);
    }

    if ((xl9555_input & XL9555_KEY1_IO) == 0)
    {
        key_mask |= (1u << 1);
    }

    if ((xl9555_input & XL9555_KEY2_IO) == 0)
    {
        key_mask |= (1u << 2);
    }

    if ((xl9555_input & XL9555_KEY3_IO) == 0)
    {
        key_mask |= (1u << 3);
    }

    return key_mask;
}

static enum InputKeyID inputKeyIdByIndex(const uint8_t key_index)
{
    switch (key_index)
    {
        case 0:
        {
            return INPUT_KEY_0;
        }
        case 1:
        {
            return INPUT_KEY_1;
        }
        case 2:
        {
            return INPUT_KEY_2;
        }
        case 3:
        {
            return INPUT_KEY_3;
        }
        default:
        {
            return INPUT_KEY_NONE;
        }
    }
}

static void inputUpdatePressedState(const uint8_t current_pressed_mask,
                                    const uint64_t now_ms,
                                    const uint8_t emit_events)
{
    uint8_t key_index;

    for (key_index = 0; key_index < 4; ++key_index)
    {
        const uint8_t key_bit = (uint8_t)(1u << key_index);
        const uint8_t was_pressed = (g_input_state.key_pressed_mask & key_bit) != 0;
        const uint8_t is_pressed = (current_pressed_mask & key_bit) != 0;

        if (!was_pressed && is_pressed)
        {
            g_input_state.key_press_start_ms[key_index] = now_ms;

            if (emit_events)
            {
                const InputKeyEvent event = {
                    .key_id = inputKeyIdByIndex(key_index),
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

            if (emit_events)
            {
                const InputKeyEvent event = {
                    .key_id = inputKeyIdByIndex(key_index),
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

static int inputScanKeys(const uint8_t emit_events)
{
    uint16_t xl9555_input = 0;

    if (inputReadXL9555Input(&xl9555_input) != 0)
    {
        return 1;
    }

    const uint64_t now_ms = inputNowMs();
    const uint8_t current_pressed_mask = inputConvertToPressedMask(xl9555_input);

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
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            if (inputWorkerStopRequested())
            {
                break;
            }

            platformDelayMs(KEY_SCAN_INTERVAL_MS);
            if (inputWorkerStopRequested())
            {
                break;
            }

            (void)inputScanKeys(1);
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

        (void)inputScanKeys(1);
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

int input_default_init(void)
{
    const uint8_t cfg_payload[] = {
        XL9555_CONFIG_PORT0_REG,
        0x03,
        0xF0,
    };
    if (g_input_state.initialized)
    {
        return 0;
    }

    const int i2c_init_ret = device_i2c_init(&g_input_i2c_attr);

    if (i2c_init_ret != 0 && i2c_init_ret != 2)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to init key i2c bus.");
        return 1;
    }

    (void)memset(&g_input_state, 0, sizeof(g_input_state));
    g_input_state.last_scan_ms = inputNowMs();

    if (device_i2c_write(&g_input_i2c_attr,
                         XL9555_ADDR,
                         cfg_payload,
                         sizeof(cfg_payload))
        != 0)
    {
        PLATFORM_LOGW(LOG_TAG, "Failed to configure xl9555 input pins.");
    }

    if (inputDefaultSetupInterrupt() != 0)
    {
#if INPUT_DEFAULT_XL9555_INT_GPIO >= 0
        PLATFORM_LOGW(LOG_TAG,
                      "XL9555 INT unavailable on gpio=%d, falling back to timed worker.",
                      INPUT_DEFAULT_XL9555_INT_GPIO);
#endif
    }

    if (inputDefaultStartWorker() != 0)
    {
        inputDefaultTeardownInterrupt();
        device_i2c_deinit(&g_input_i2c_attr);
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

void input_default_deinit(void)
{
    if (!g_input_state.initialized)
    {
        return;
    }

    inputDefaultTeardownInterrupt();
    inputDefaultStopWorker();
    device_i2c_deinit(&g_input_i2c_attr);
    (void)memset(&g_input_state, 0, sizeof(g_input_state));
    PLATFORM_LOGI(LOG_TAG, "XL9555 key input deinitialized.");
}

int input_default_dequeue_key_event(InputKeyEvent *event)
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

int input_default_poll_key_event(InputKeyEvent *event)
{
    return input_default_dequeue_key_event(event);
}
