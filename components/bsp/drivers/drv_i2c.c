#include <stddef.h>

#include "driver/gpio.h"
#include "driver/i2c.h"

#include "drv_i2c.h"
#include "drv_i2c_sw.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_sync.h"

#ifndef LOG_TAG
#define LOG_TAG ("drv_i2c")
#endif

enum
{
    DEVICE_I2C_BUS_MAX = 4,
};

struct I2CBusState
{
    uint8_t initialized;
    uint32_t ref_count;

    DeviceI2CPortId port_id;
    struct DeviceI2CConfig config;
    uint32_t rx_buf_size;
    uint32_t tx_buf_size;
    int intr_alloc_flags;
};

static struct I2CBusState g_i2c_bus_state[DEVICE_I2C_BUS_MAX] = {0};

static i2c_port_t deviceI2CToNativePort(const DeviceI2CPortId port_id)
{
    return (i2c_port_t)port_id;
}

/* Logical ports 0/1 stay on the hardware I2C controllers. Port 2 is not a
 * hardware controller on this SoC (ESP32-S3 has only 2), so it is routed to
 * the software (bit-bang) backend instead. */
static int deviceI2CUsesSoftwareBackend(const DeviceI2CPortId port_id)
{
    return port_id == DEVICE_I2C_PORT_2;
}

/* Hardware transactions take their wait timeout in RTOS ticks, while the
 * software backend takes a millisecond timeout. Convert with the configured
 * tick rate so both backends keep the same timeout semantics. */
static uint32_t deviceI2CToSoftwareTimeoutMs(const struct I2CAttribute *attr)
{
    const uint64_t timeout_ms =
        (uint64_t)attr->ticks_to_wait * (uint64_t)portTICK_PERIOD_MS;

    if (timeout_ms > (uint64_t)UINT32_MAX)
    {
        return UINT32_MAX;
    }

    return (uint32_t)timeout_ms;
}

static i2c_mode_t deviceI2CToNativeMode(const enum DeviceI2CMode mode)
{
    switch (mode)
    {
        case DEVICE_I2C_MODE_MASTER:
        default:
            return I2C_MODE_MASTER;
    }
}

static int deviceI2CGetBusIndex(const DeviceI2CPortId port_id)
{
    const int port_index = (int)port_id;

    if (port_index < 0 || port_index >= DEVICE_I2C_BUS_MAX)
    {
        return -1;
    }

    return port_index;
}

static int deviceI2CIsSameConfig(const struct I2CAttribute *attr,
                                 const struct I2CBusState *state)
{
    if (attr->port_id != state->port_id
        || attr->rx_buf_size != state->rx_buf_size
        || attr->tx_buf_size != state->tx_buf_size
        || attr->intr_alloc_flags != state->intr_alloc_flags)
    {
        return 0;
    }

    if (attr->port_cfg.mode != state->config.mode
        || attr->port_cfg.sda_pin != state->config.sda_pin
        || attr->port_cfg.scl_pin != state->config.scl_pin
        || attr->port_cfg.sda_pullup_en != state->config.sda_pullup_en
        || attr->port_cfg.scl_pullup_en != state->config.scl_pullup_en
        || attr->port_cfg.clk_speed_hz != state->config.clk_speed_hz
        || attr->port_cfg.clk_flags != state->config.clk_flags)
    {
        return 0;
    }

    return 1;
}

int device_i2c_init(const struct I2CAttribute *attr)
{
    int ret_code;
    int bus_index;
    struct I2CBusState *state;
    i2c_config_t native_config;

    if (attr == NULL)
    {
        return 1;
    }

    if (platformGlobalLock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER,
                           PLATFORM_LOCK_WAIT_FOREVER)
        != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to lock i2c bus manager.");
        return 6;
    }

    ret_code = 0;

    bus_index = deviceI2CGetBusIndex(attr->port_id);
    if (bus_index < 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Unsupported i2c bus id %d.", attr->port_id);
        ret_code = 2;
        goto unlock;
    }

    state = &g_i2c_bus_state[bus_index];
    if (!state->initialized)
    {
        if (deviceI2CUsesSoftwareBackend(attr->port_id))
        {
            if (drv_i2c_sw_init(&attr->port_cfg) != 0)
            {
                PLATFORM_LOGE(LOG_TAG,
                              "Failed to configure software i2c bus %d.",
                              attr->port_id);
                ret_code = 3;
                goto unlock;
            }
        }
        else
        {
            native_config = (i2c_config_t){
                .mode = deviceI2CToNativeMode(attr->port_cfg.mode),
                .sda_io_num = attr->port_cfg.sda_pin,
                .scl_io_num = attr->port_cfg.scl_pin,
                .sda_pullup_en = attr->port_cfg.sda_pullup_en ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
                .scl_pullup_en = attr->port_cfg.scl_pullup_en ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
                .master.clk_speed = attr->port_cfg.clk_speed_hz,
                .clk_flags = attr->port_cfg.clk_flags,
            };

            if (i2c_param_config(deviceI2CToNativePort(attr->port_id), &native_config) != ESP_OK)
            {
                PLATFORM_LOGE(LOG_TAG, "Failed to configure i2c bus %d.", attr->port_id);
                ret_code = 3;
                goto unlock;
            }

            if (i2c_driver_install(deviceI2CToNativePort(attr->port_id),
                                   deviceI2CToNativeMode(attr->port_cfg.mode),
                                   attr->rx_buf_size,
                                   attr->tx_buf_size,
                                   attr->intr_alloc_flags)
                != ESP_OK)
            {
                PLATFORM_LOGE(LOG_TAG, "Failed to install i2c bus %d.", attr->port_id);
                ret_code = 4;
                goto unlock;
            }
        }

        state->initialized = 1;
        state->ref_count = 1;
        state->port_id = attr->port_id;
        state->config = attr->port_cfg;
        state->rx_buf_size = attr->rx_buf_size;
        state->tx_buf_size = attr->tx_buf_size;
        state->intr_alloc_flags = attr->intr_alloc_flags;
        PLATFORM_LOGI(LOG_TAG,
                      "I2C bus %d initialized, ref_count=%u.",
                      attr->port_id,
                      state->ref_count);
        ret_code = 0;
        goto unlock;
    }

    if (!deviceI2CIsSameConfig(attr, state))
    {
        PLATFORM_LOGE(LOG_TAG, "I2C bus %d config mismatch for shared use.", attr->port_id);
        ret_code = 5;
        goto unlock;
    }

    state->ref_count++;
    PLATFORM_LOGD(LOG_TAG,
                  "I2C bus %d shared, ref_count=%u.",
                  attr->port_id,
                  state->ref_count);
    ret_code = 2;

unlock:
    (void)platformGlobalUnlock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER);
    return ret_code;
}

void device_i2c_deinit(const struct I2CAttribute *attr)
{
    int bus_index;
    struct I2CBusState *state;

    if (attr == NULL)
    {
        return;
    }

    if (platformGlobalLock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER,
                           PLATFORM_LOCK_WAIT_FOREVER)
        != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to lock i2c bus manager.");
        return;
    }

    bus_index = deviceI2CGetBusIndex(attr->port_id);
    if (bus_index < 0)
    {
        goto unlock;
    }

    state = &g_i2c_bus_state[bus_index];
    if (!state->initialized || state->ref_count == 0)
    {
        goto unlock;
    }

    state->ref_count--;
    if (state->ref_count > 0)
    {
        PLATFORM_LOGD(LOG_TAG,
                      "I2C bus %d release, ref_count=%u.",
                      attr->port_id,
                      state->ref_count);
        goto unlock;
    }

    if (deviceI2CUsesSoftwareBackend(attr->port_id))
    {
        drv_i2c_sw_deinit();
    }
    else
    {
        (void)i2c_driver_delete(deviceI2CToNativePort(attr->port_id));
    }

    state->initialized = 0;
    PLATFORM_LOGI(LOG_TAG, "I2C bus %d deinitialized.", attr->port_id);

unlock:
    (void)platformGlobalUnlock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER);
}

int device_i2c_write(const struct I2CAttribute *attr,
                     const uint8_t dev_addr,
                     const uint8_t *data,
                     const uint32_t data_len)
{
    int ret_code;
    int bus_index;
    struct I2CBusState *state;

    if (attr == NULL || data == NULL || data_len == 0)
    {
        return 1;
    }

    if (platformGlobalLock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER,
                           PLATFORM_LOCK_WAIT_FOREVER)
        != 0)
    {
        return 3;
    }

    bus_index = deviceI2CGetBusIndex(attr->port_id);
    if (bus_index < 0)
    {
        ret_code = 4;
        goto unlock;
    }

    state = &g_i2c_bus_state[bus_index];
    if (!state->initialized || state->ref_count == 0)
    {
        ret_code = 5;
        goto unlock;
    }

    if (deviceI2CUsesSoftwareBackend(attr->port_id))
    {
        ret_code = drv_i2c_sw_write(dev_addr,
                                    data,
                                    data_len,
                                    deviceI2CToSoftwareTimeoutMs(attr));
        goto unlock;
    }

    ret_code = i2c_master_write_to_device(deviceI2CToNativePort(attr->port_id),
                                          dev_addr,
                                          data,
                                          data_len,
                                          attr->ticks_to_wait)
        == ESP_OK
        ? 0
        : 2;

unlock:
    (void)platformGlobalUnlock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER);
    return ret_code;
}

int device_i2c_read(const struct I2CAttribute *attr,
                    const uint8_t dev_addr,
                    uint8_t *data,
                    const uint32_t data_len)
{
    int ret_code;
    int bus_index;
    struct I2CBusState *state;

    if (attr == NULL || data == NULL || data_len == 0)
    {
        return 1;
    }

    if (platformGlobalLock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER,
                           PLATFORM_LOCK_WAIT_FOREVER)
        != 0)
    {
        return 3;
    }

    bus_index = deviceI2CGetBusIndex(attr->port_id);
    if (bus_index < 0)
    {
        ret_code = 4;
        goto unlock;
    }

    state = &g_i2c_bus_state[bus_index];
    if (!state->initialized || state->ref_count == 0)
    {
        ret_code = 5;
        goto unlock;
    }

    if (deviceI2CUsesSoftwareBackend(attr->port_id))
    {
        ret_code = drv_i2c_sw_read(dev_addr,
                                   data,
                                   data_len,
                                   deviceI2CToSoftwareTimeoutMs(attr));
        goto unlock;
    }

    ret_code = i2c_master_read_from_device(deviceI2CToNativePort(attr->port_id),
                                           dev_addr,
                                           data,
                                           data_len,
                                           attr->ticks_to_wait)
        == ESP_OK
        ? 0
        : 2;

unlock:
    (void)platformGlobalUnlock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER);
    return ret_code;
}

int device_i2c_write_read(const struct I2CAttribute *attr,
                          const uint8_t dev_addr,
                          const uint8_t *write_data,
                          const uint32_t write_data_len,
                          uint8_t *read_data,
                          const uint32_t read_data_len)
{
    int ret_code;
    int bus_index;
    struct I2CBusState *state;

    if (attr == NULL || write_data == NULL || read_data == NULL
        || write_data_len == 0 || read_data_len == 0)
    {
        return 1;
    }

    if (platformGlobalLock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER,
                           PLATFORM_LOCK_WAIT_FOREVER)
        != 0)
    {
        return 3;
    }

    bus_index = deviceI2CGetBusIndex(attr->port_id);
    if (bus_index < 0)
    {
        ret_code = 4;
        goto unlock;
    }

    state = &g_i2c_bus_state[bus_index];
    if (!state->initialized || state->ref_count == 0)
    {
        ret_code = 5;
        goto unlock;
    }

    if (deviceI2CUsesSoftwareBackend(attr->port_id))
    {
        ret_code = drv_i2c_sw_write_read(dev_addr,
                                         write_data,
                                         write_data_len,
                                         read_data,
                                         read_data_len,
                                         deviceI2CToSoftwareTimeoutMs(attr));
        goto unlock;
    }

    const esp_err_t err = i2c_master_write_read_device(
        deviceI2CToNativePort(attr->port_id),
        dev_addr,
        write_data,
        write_data_len,
        read_data,
        read_data_len,
        attr->ticks_to_wait);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "I2C write-read failed on port %d, address 0x%02x: %s.",
                      attr->port_id,
                      dev_addr,
                      esp_err_to_name(err));
        ret_code = 2;
    }
    else
    {
        ret_code = 0;
    }

unlock:
    (void)platformGlobalUnlock(PLATFORM_GLOBAL_LOCK_I2C_BUS_MANAGER);
    return ret_code;
}
