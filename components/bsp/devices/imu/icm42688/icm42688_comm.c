#include <stddef.h>
#include <string.h>

#include "drv_i2c.h"
#include "drv_spi.h"

#include "imu/icm42688_comm.h"

enum
{
    ICM42688_COMM_SPI_READ_FLAG = 0x80,
    ICM42688_COMM_SPI_WRITE_MASK = 0x7F,
    ICM42688_COMM_SPI_FRAME_MAX_BYTES = 64,
};

int icm42688_comm_init(const IMUCommConfig *comm_cfg)
{
    if (comm_cfg == NULL)
    {
        return 1;
    }

    if (comm_cfg->type == IMU_COMM_TYPE_I2C)
    {
        if (comm_cfg->i2c_attr == NULL)
        {
            return 2;
        }

        /* Keep direct icm42688_init() callers working too: a shared
         * SPI/I2C IMU only answers I2C while its interface-select pin is
         * high and its address strap is at the configured level. */
        imu_comm_prepare_i2c_straps(comm_cfg);
        return device_i2c_init(comm_cfg->i2c_attr);
    }

    if (comm_cfg->type == IMU_COMM_TYPE_SPI)
    {
        if (comm_cfg->spi_attr == NULL)
        {
            return 2;
        }

        return device_spi_init(comm_cfg->spi_attr);
    }

    return 3;
}

void icm42688_comm_deinit(const IMUCommConfig *comm_cfg)
{
    if (comm_cfg == NULL)
    {
        return;
    }

    if (comm_cfg->type == IMU_COMM_TYPE_I2C)
    {
        device_i2c_deinit(comm_cfg->i2c_attr);
        return;
    }

    if (comm_cfg->type == IMU_COMM_TYPE_SPI)
    {
        device_spi_deinit(comm_cfg->spi_attr);
    }
}

int icm42688_comm_read_regs(const IMUCommConfig *comm_cfg,
                            const uint8_t dev_addr,
                            const uint8_t reg,
                            uint8_t *buffer,
                            const uint32_t buffer_size)
{
    if (comm_cfg == NULL || buffer == NULL || buffer_size == 0)
    {
        return 1;
    }

    if (comm_cfg->type == IMU_COMM_TYPE_I2C)
    {
        return device_i2c_write_read(comm_cfg->i2c_attr,
                                     dev_addr,
                                     &reg,
                                     1,
                                     buffer,
                                     buffer_size);
    }

    if (comm_cfg->type == IMU_COMM_TYPE_SPI)
    {
        uint8_t tx[ICM42688_COMM_SPI_FRAME_MAX_BYTES] = {0};
        uint8_t rx[ICM42688_COMM_SPI_FRAME_MAX_BYTES] = {0};

        if (buffer_size + 1 > ICM42688_COMM_SPI_FRAME_MAX_BYTES)
        {
            return 2;
        }

        tx[0] = (uint8_t)(reg | ICM42688_COMM_SPI_READ_FLAG);
        if (device_spi_transceive(comm_cfg->spi_attr,
                                  tx,
                                  rx,
                                  buffer_size + 1)
            != 0)
        {
            return 3;
        }

        (void)memcpy(buffer, &rx[1], buffer_size);
        return 0;
    }

    return 4;
}

int icm42688_comm_write_regs(const IMUCommConfig *comm_cfg,
                             const uint8_t dev_addr,
                             const uint8_t reg,
                             const uint8_t *buffer,
                             const uint32_t buffer_size)
{
    if (comm_cfg == NULL || buffer == NULL || buffer_size == 0)
    {
        return 1;
    }

    if (comm_cfg->type == IMU_COMM_TYPE_I2C)
    {
        uint8_t tx[ICM42688_COMM_SPI_FRAME_MAX_BYTES] = {0};

        if (buffer_size + 1 > ICM42688_COMM_SPI_FRAME_MAX_BYTES)
        {
            return 2;
        }

        tx[0] = reg;
        (void)memcpy(&tx[1], buffer, buffer_size);
        return device_i2c_write(comm_cfg->i2c_attr,
                                dev_addr,
                                tx,
                                buffer_size + 1);
    }

    if (comm_cfg->type == IMU_COMM_TYPE_SPI)
    {
        uint8_t tx[ICM42688_COMM_SPI_FRAME_MAX_BYTES] = {0};

        if (buffer_size + 1 > ICM42688_COMM_SPI_FRAME_MAX_BYTES)
        {
            return 2;
        }

        tx[0] = (uint8_t)(reg & ICM42688_COMM_SPI_WRITE_MASK);
        (void)memcpy(&tx[1], buffer, buffer_size);
        return device_spi_write(comm_cfg->spi_attr,
                                tx,
                                buffer_size + 1);
    }

    return 4;
}
