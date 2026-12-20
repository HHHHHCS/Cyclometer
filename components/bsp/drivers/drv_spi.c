#include <stddef.h>

#include "driver/spi_master.h"

#include "drv_spi.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_sync.h"

#ifndef LOG_TAG
#define LOG_TAG ("drv_spi")
#endif

enum
{
    DEVICE_SPI_BUS_MAX = 5,
    DEVICE_SPI_DEVICE_MAX = 8,
};

struct SPIBusState
{
    uint8_t initialized;
    uint32_t ref_count;

    DeviceSPIHostId host_id;
    struct DeviceSPIBusConfig config;
};

struct SPIDeviceState
{
    uint8_t initialized;
    uint32_t ref_count;

    DeviceSPIHostId host_id;
    struct DeviceSPIDeviceConfig config;
    spi_device_handle_t handle;
};

static struct SPIBusState g_spi_bus_state[DEVICE_SPI_BUS_MAX] = {0};
static struct SPIDeviceState g_spi_device_state[DEVICE_SPI_DEVICE_MAX] = {0};

static spi_host_device_t deviceSPIToNativeHost(const DeviceSPIHostId host_id)
{
    return (spi_host_device_t)host_id;
}

static int deviceSPIGetBusIndex(const DeviceSPIHostId host_id)
{
    const int host_index = (int)host_id;

    if (host_index < 0 || host_index >= DEVICE_SPI_BUS_MAX)
    {
        return -1;
    }

    return host_index;
}

static int deviceSPIIsSameBusConfig(const struct SPIAttribute *attr,
                                    const struct SPIBusState *state)
{
    if (attr->bus_cfg.host_id != state->config.host_id
        || attr->bus_cfg.sclk_pin != state->config.sclk_pin
        || attr->bus_cfg.mosi_pin != state->config.mosi_pin
        || attr->bus_cfg.miso_pin != state->config.miso_pin
        || attr->bus_cfg.quadwp_pin != state->config.quadwp_pin
        || attr->bus_cfg.quadhd_pin != state->config.quadhd_pin
        || attr->bus_cfg.max_transfer_size != state->config.max_transfer_size
        || attr->bus_cfg.flags != state->config.flags)
    {
        return 0;
    }

    return 1;
}

static int deviceSPIIsSameDeviceConfig(const struct SPIAttribute *attr,
                                       const struct SPIDeviceState *state)
{
    if (attr->dev_cfg.cs_pin != state->config.cs_pin
        || attr->dev_cfg.clock_hz != state->config.clock_hz
        || attr->dev_cfg.mode != state->config.mode
        || attr->dev_cfg.queue_size != state->config.queue_size
        || attr->dev_cfg.flags != state->config.flags
        || attr->dev_cfg.command_bits != state->config.command_bits
        || attr->dev_cfg.address_bits != state->config.address_bits
        || attr->dev_cfg.cs_ena_pretrans != state->config.cs_ena_pretrans
        || attr->dev_cfg.cs_ena_posttrans != state->config.cs_ena_posttrans)
    {
        return 0;
    }

    return 1;
}

static int deviceSPIFindStateIndex(const struct SPIAttribute *attr)
{
    int state_index;

    for (state_index = 0; state_index < DEVICE_SPI_DEVICE_MAX; ++state_index)
    {
        const struct SPIDeviceState *state = &g_spi_device_state[state_index];
        if (!state->initialized)
        {
            continue;
        }

        if (state->host_id == attr->bus_cfg.host_id
            && deviceSPIIsSameDeviceConfig(attr, state))
        {
            return state_index;
        }
    }

    return -1;
}

static int deviceSPIFindFreeStateIndex(void)
{
    int state_index;

    for (state_index = 0; state_index < DEVICE_SPI_DEVICE_MAX; ++state_index)
    {
        if (!g_spi_device_state[state_index].initialized)
        {
            return state_index;
        }
    }

    return -1;
}

static void deviceSPIReleaseBusIfUnused(struct SPIBusState *bus_state)
{
    /* A bus freshly initialized for this attempt has no attached devices, so
     * release it and allow a later attempt with different pins to
     * re-initialize the host. */
    if (bus_state->ref_count == 0)
    {
        (void)spi_bus_free(deviceSPIToNativeHost(bus_state->host_id));
        bus_state->initialized = 0;
    }
}

int device_spi_init(const struct SPIAttribute *attr)
{
    int ret_code = 0;
    int bus_index;
    int state_index;

    struct SPIBusState *bus_state;
    struct SPIDeviceState *device_state;

    spi_bus_config_t bus_config;
    spi_device_interface_config_t dev_config;
    spi_device_handle_t handle;

    if (attr == NULL)
    {
        return 1;
    }

    if (platformGlobalLock(PLATFORM_GLOBAL_LOCK_SPI_BUS_MANAGER,
                           PLATFORM_LOCK_WAIT_FOREVER)
        != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to lock spi bus manager.");
        return 2;
    }

    bus_index = deviceSPIGetBusIndex(attr->bus_cfg.host_id);
    if (bus_index < 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Unsupported spi host id %d.", attr->bus_cfg.host_id);
        ret_code = 3;
        goto unlock;
    }

    bus_state = &g_spi_bus_state[bus_index];
    if (!bus_state->initialized)
    {
        bus_config = (spi_bus_config_t){
            .mosi_io_num = attr->bus_cfg.mosi_pin,
            .miso_io_num = attr->bus_cfg.miso_pin,
            .sclk_io_num = attr->bus_cfg.sclk_pin,
            .quadwp_io_num = attr->bus_cfg.quadwp_pin,
            .quadhd_io_num = attr->bus_cfg.quadhd_pin,
            .max_transfer_sz = (int)attr->bus_cfg.max_transfer_size,
            .flags = attr->bus_cfg.flags,
            .isr_cpu_id = ESP_INTR_CPU_AFFINITY_AUTO,
            .intr_flags = 0,
        };

        if (spi_bus_initialize(deviceSPIToNativeHost(attr->bus_cfg.host_id),
                               &bus_config,
                               SPI_DMA_CH_AUTO)
            != ESP_OK)
        {
            PLATFORM_LOGE(LOG_TAG, "Failed to initialize spi bus %d.", attr->bus_cfg.host_id);
            ret_code = 4;
            goto unlock;
        }

        bus_state->initialized = 1;
        bus_state->ref_count = 0;
        bus_state->host_id = attr->bus_cfg.host_id;
        bus_state->config = attr->bus_cfg;
        PLATFORM_LOGI(LOG_TAG, "SPI bus %d initialized.", attr->bus_cfg.host_id);
    }
    else if (!deviceSPIIsSameBusConfig(attr, bus_state))
    {
        PLATFORM_LOGE(LOG_TAG, "SPI bus %d config mismatch for shared use.", attr->bus_cfg.host_id);
        ret_code = 5;
        goto unlock;
    }

    state_index = deviceSPIFindStateIndex(attr);
    if (state_index >= 0)
    {
        device_state = &g_spi_device_state[state_index];
        device_state->ref_count++;
        bus_state->ref_count++;
        PLATFORM_LOGD(LOG_TAG,
                      "SPI device shared host=%d cs=%d ref=%u.",
                      attr->bus_cfg.host_id,
                      attr->dev_cfg.cs_pin,
                      device_state->ref_count);
        ret_code = 2;
        goto unlock;
    }

    state_index = deviceSPIFindFreeStateIndex();
    if (state_index < 0)
    {
        PLATFORM_LOGE(LOG_TAG, "No free SPI device slots.");
        deviceSPIReleaseBusIfUnused(bus_state);
        ret_code = 6;
        goto unlock;
    }

    dev_config = (spi_device_interface_config_t){
        .clock_speed_hz = (int)attr->dev_cfg.clock_hz,
        .mode = (uint8_t)attr->dev_cfg.mode,
        .spics_io_num = attr->dev_cfg.cs_pin,
        .queue_size = (int)attr->dev_cfg.queue_size,
        .flags = attr->dev_cfg.flags,
        .command_bits = attr->dev_cfg.command_bits,
        .address_bits = attr->dev_cfg.address_bits,
        .cs_ena_pretrans = attr->dev_cfg.cs_ena_pretrans,
        .cs_ena_posttrans = attr->dev_cfg.cs_ena_posttrans,
    };

    if (spi_bus_add_device(deviceSPIToNativeHost(attr->bus_cfg.host_id),
                           &dev_config,
                           &handle)
        != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to add SPI device host=%d cs=%d.",
                      attr->bus_cfg.host_id,
                      attr->dev_cfg.cs_pin);
        deviceSPIReleaseBusIfUnused(bus_state);
        ret_code = 7;
        goto unlock;
    }

    device_state = &g_spi_device_state[state_index];
    device_state->initialized = 1;
    device_state->ref_count = 1;
    device_state->host_id = attr->bus_cfg.host_id;
    device_state->config = attr->dev_cfg;
    device_state->handle = handle;
    bus_state->ref_count++;

    PLATFORM_LOGI(LOG_TAG,
                  "SPI device initialized host=%d cs=%d.",
                  attr->bus_cfg.host_id,
                  attr->dev_cfg.cs_pin);
    ret_code = 0;

unlock:
    (void)platformGlobalUnlock(PLATFORM_GLOBAL_LOCK_SPI_BUS_MANAGER);
    return ret_code;
}

void device_spi_deinit(const struct SPIAttribute *attr)
{
    int bus_index;
    int state_index;
    struct SPIBusState *bus_state;
    struct SPIDeviceState *device_state;

    if (attr == NULL)
    {
        return;
    }

    if (platformGlobalLock(PLATFORM_GLOBAL_LOCK_SPI_BUS_MANAGER,
                           PLATFORM_LOCK_WAIT_FOREVER)
        != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to lock spi bus manager.");
        return;
    }

    bus_index = deviceSPIGetBusIndex(attr->bus_cfg.host_id);
    if (bus_index < 0)
    {
        goto unlock;
    }

    bus_state = &g_spi_bus_state[bus_index];
    if (!bus_state->initialized || bus_state->ref_count == 0)
    {
        goto unlock;
    }

    state_index = deviceSPIFindStateIndex(attr);
    if (state_index < 0)
    {
        goto unlock;
    }

    device_state = &g_spi_device_state[state_index];
    if (!device_state->initialized || device_state->ref_count == 0)
    {
        goto unlock;
    }

    device_state->ref_count--;
    bus_state->ref_count--;

    if (device_state->ref_count == 0)
    {
        (void)spi_bus_remove_device(device_state->handle);
        device_state->initialized = 0;
        device_state->handle = NULL;
        PLATFORM_LOGI(LOG_TAG,
                      "SPI device removed host=%d cs=%d.",
                      attr->bus_cfg.host_id,
                      attr->dev_cfg.cs_pin);
    }

    if (bus_state->ref_count == 0)
    {
        (void)spi_bus_free(deviceSPIToNativeHost(attr->bus_cfg.host_id));
        bus_state->initialized = 0;
        PLATFORM_LOGI(LOG_TAG, "SPI bus %d deinitialized.", attr->bus_cfg.host_id);
    }

unlock:
    (void)platformGlobalUnlock(PLATFORM_GLOBAL_LOCK_SPI_BUS_MANAGER);
}

static int deviceSPITransmit(const struct SPIAttribute *attr,
                             const uint8_t *tx_data,
                             uint8_t *rx_data,
                             const uint32_t data_len)
{
    int bus_index;
    int state_index;
    int ret_code;
    struct SPIBusState *bus_state;
    struct SPIDeviceState *device_state;
    spi_transaction_t transaction;

    if (attr == NULL || data_len == 0)
    {
        return 1;
    }

    if (platformGlobalLock(PLATFORM_GLOBAL_LOCK_SPI_BUS_MANAGER,
                           PLATFORM_LOCK_WAIT_FOREVER)
        != 0)
    {
        return 3;
    }

    bus_index = deviceSPIGetBusIndex(attr->bus_cfg.host_id);
    if (bus_index < 0)
    {
        ret_code = 4;
        goto unlock;
    }

    bus_state = &g_spi_bus_state[bus_index];
    if (!bus_state->initialized || bus_state->ref_count == 0)
    {
        ret_code = 5;
        goto unlock;
    }

    state_index = deviceSPIFindStateIndex(attr);
    if (state_index < 0)
    {
        ret_code = 6;
        goto unlock;
    }

    device_state = &g_spi_device_state[state_index];

    transaction = (spi_transaction_t){
        .flags = 0,
        .cmd = 0,
        .addr = 0,
        .length = data_len * 8,
        .rxlength = data_len * 8,
        .tx_buffer = tx_data,
        .rx_buffer = rx_data,
        .user = NULL,
    };

    ret_code = spi_device_polling_transmit(device_state->handle, &transaction) == ESP_OK
        ? 0
        : 2;

unlock:
    (void)platformGlobalUnlock(PLATFORM_GLOBAL_LOCK_SPI_BUS_MANAGER);
    return ret_code;
}

int device_spi_write(const struct SPIAttribute *attr,
                     const uint8_t *tx_data,
                     const uint32_t data_len)
{
    if (tx_data == NULL)
    {
        return 1;
    }

    return deviceSPITransmit(attr, tx_data, NULL, data_len);
}

int device_spi_transceive(const struct SPIAttribute *attr,
                          const uint8_t *tx_data,
                          uint8_t *rx_data,
                          const uint32_t data_len)
{
    if (tx_data == NULL || rx_data == NULL)
    {
        return 1;
    }

    return deviceSPITransmit(attr, tx_data, rx_data, data_len);
}
