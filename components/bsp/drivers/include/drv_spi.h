#pragma once

#include <stdint.h>

typedef int32_t DeviceSPIHostId;

enum
{
    DEVICE_SPI_HOST_2 = 1,
    DEVICE_SPI_HOST_3 = 2,
};

enum DeviceSPIMode
{
    DEVICE_SPI_MODE_0 = 0,
    DEVICE_SPI_MODE_1 = 1,
    DEVICE_SPI_MODE_2 = 2,
    DEVICE_SPI_MODE_3 = 3,
};

struct DeviceSPIBusConfig
{
    DeviceSPIHostId host_id;
    int sclk_pin;
    int mosi_pin;
    int miso_pin;
    int quadwp_pin;
    int quadhd_pin;
    uint32_t max_transfer_size;
    uint32_t flags;
};

struct DeviceSPIDeviceConfig
{
    int cs_pin;
    uint32_t clock_hz;
    enum DeviceSPIMode mode;
    uint32_t queue_size;
    uint32_t flags;
    uint8_t command_bits;
    uint8_t address_bits;
    uint8_t cs_ena_pretrans;
    uint8_t cs_ena_posttrans;
};

struct SPIAttribute
{
    struct DeviceSPIBusConfig bus_cfg;
    struct DeviceSPIDeviceConfig dev_cfg;
    uint32_t ticks_to_wait;
};

#define DEFAULT_SPI_BUS_CONFIG { \
    .host_id = DEVICE_SPI_HOST_2, \
    .sclk_pin = -1, \
    .mosi_pin = -1, \
    .miso_pin = -1, \
    .quadwp_pin = -1, \
    .quadhd_pin = -1, \
    .max_transfer_size = 64, \
    .flags = 0, \
}

#define DEFAULT_SPI_DEVICE_CONFIG { \
    .cs_pin = -1, \
    .clock_hz = 1000000, \
    .mode = DEVICE_SPI_MODE_0, \
    .queue_size = 1, \
    .flags = 0, \
    .command_bits = 0, \
    .address_bits = 0, \
    .cs_ena_pretrans = 0, \
    .cs_ena_posttrans = 0, \
}

int device_spi_init(const struct SPIAttribute *attr);
void device_spi_deinit(const struct SPIAttribute *attr);

int device_spi_write(const struct SPIAttribute *attr,
                     const uint8_t *tx_data,
                     uint32_t data_len);

int device_spi_transceive(const struct SPIAttribute *attr,
                          const uint8_t *tx_data,
                          uint8_t *rx_data,
                          uint32_t data_len);
