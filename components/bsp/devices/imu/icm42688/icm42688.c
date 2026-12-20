#include <stddef.h>

#include "imu/icm42688.h"

/* The ICM-42688-P owns its own SPI/I2C register access layer (8-bit register
 * address, 0x80 SPI read flag, big-endian burst reads). */
#include "imu/icm42688_comm.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("icm42688")
#endif

/* Bank-0 register addresses and field encodings.
 * Source: Linux kernel IIO driver drivers/iio/imu/inv_icm42600/inv_icm42600.h
 * (Copyright (C) 2020 Invensense, Inc.), which this driver mirrors.
 */
enum
{
    ICM42688_REG_WHO_AM_I = 0x75,
    ICM42688_REG_DEVICE_CONFIG = 0x11,
    ICM42688_REG_INT_STATUS = 0x2D,
    ICM42688_REG_BANK_SEL = 0x76,
    ICM42688_REG_INTF_CONFIG0 = 0x4C,
    ICM42688_REG_PWR_MGMT0 = 0x4E,
    ICM42688_REG_GYRO_CONFIG0 = 0x4F,
    ICM42688_REG_ACCEL_CONFIG0 = 0x50,
    ICM42688_REG_TEMP_DATA = 0x1D,
};

enum
{
    /* REG_WHO_AM_I for the ICM-42688-P (Linux INV_ICM42600_WHOAMI_ICM42688). */
    ICM42688_WHO_AM_I_VALUE = 0x47,
    /* DEVICE_CONFIG bit 0 = soft reset. */
    ICM42688_DEVICE_CONFIG_SOFT_RESET = 0x01,
    /* INT_STATUS bit 4 = reset done. */
    ICM42688_INT_STATUS_RESET_DONE = 0x10,
    /* INTF_CONFIG0 bit 4 = sensor data big-endian (the reset default). */
    ICM42688_INTF_CONFIG0_SENSOR_DATA_ENDIAN = 0x10,
    /* REG_BANK_SEL bits [2:0], bank 0 holds every register used here. */
    ICM42688_BANK_SEL_USER0 = 0x00,
    /* PWR_MGMT0: gyro mode bits [3:2], accel mode bits [1:0], temp_dis bit 5. */
    ICM42688_PWR_MGMT0_GYRO_MODE_POS = 2,
    ICM42688_PWR_MGMT0_ACCEL_MODE_POS = 0,
    ICM42688_SENSOR_MODE_LOW_NOISE = 0x03,
    /* GYRO_CONFIG0/ACCEL_CONFIG0: FS bits [7:5], ODR bits [3:0]. */
    ICM42688_CONFIG_FS_POS = 5,
    ICM42688_CONFIG_ODR_POS = 0,
    ICM42688_GYRO_FS_2000DPS = 0x00,
    ICM42688_ACCEL_FS_16G = 0x00,
    ICM42688_ODR_100HZ = 0x08,
};

enum
{
    /* Burst is temp (2) + accel XYZ (6) + gyro XYZ (6), all big-endian. */
    ICM42688_BURST_SIZE = 14,
    /* The part still NACKs status reads for a few ms after soft reset on this
     * board; this settle plus the polling loop below avoid transient errors. */
    ICM42688_RESET_DELAY_MS = 10,
    ICM42688_RESET_POLL_RETRIES = 5,
    /* INV_ICM42600_GYRO_STARTUP_TIME_MS, the longest of the accel/gyro/temp
     * sensor startup times the reference waits for after enabling sensors. */
    ICM42688_STARTUP_SETTLE_MS = 60,
};

/* Conversion constants for the configured full scales.
 * accel +/-16 g  : 2048 LSB/g  = 0.004788403 m/s^2 per LSB
 * gyro  +/-2000dps: 32768/2000 = 16.384 LSB/dps
 * temp          : T[degC] = raw / 132.48 + 25
 */
enum
{
    ICM42688_ACCEL_LSB_PER_G = 2048,
};

#define ICM42688_GYRO_LSB_PER_DPS ((float)32768.0f / 2000.0f)
#define ICM42688_TEMP_LSB_PER_DEGC ((float)132.48f)
#define ICM42688_TEMP_OFFSET_DEGC ((float)25.0f)

static int16_t icm42688_combine_bytes(const uint8_t high, const uint8_t low)
{
    return (int16_t)(((uint16_t)high << 8) | low);
}

static uint8_t icm42688_get_dev_addr(const IMUCommConfig *comm_cfg)
{
    if (comm_cfg->type == IMU_COMM_TYPE_I2C)
    {
        return comm_cfg->i2c_dev_addr;
    }

    return 0;
}

static int icm42688_write_reg(const IMUCommConfig *comm_cfg,
                              const uint8_t dev_addr,
                              const uint8_t reg,
                              const uint8_t value)
{
    return icm42688_comm_write_regs(comm_cfg,
                                dev_addr,
                                reg,
                                &value,
                                1);
}

static int icm42688_read_regs(const IMUCommConfig *comm_cfg,
                              const uint8_t dev_addr,
                              const uint8_t reg,
                              uint8_t *buffer,
                              const uint32_t buffer_size)
{
    return icm42688_comm_read_regs(comm_cfg,
                               dev_addr,
                               reg,
                               buffer,
                               buffer_size);
}

static int icm42688_read_reg(const IMUCommConfig *comm_cfg,
                             const uint8_t dev_addr,
                             const uint8_t reg,
                             uint8_t *value)
{
    return icm42688_read_regs(comm_cfg, dev_addr, reg, value, 1);
}

/* Reads one bank-0 register and writes back value | mask. All registers used
 * here live in user bank 0, selected explicitly for determinism. */
static int icm42688_set_reg_bits(const IMUCommConfig *comm_cfg,
                                 const uint8_t dev_addr,
                                 const uint8_t reg,
                                 const uint8_t mask)
{
    uint8_t value = 0;

    if (icm42688_read_reg(comm_cfg, dev_addr, reg, &value) != 0)
    {
        return 1;
    }

    return icm42688_write_reg(comm_cfg,
                              dev_addr,
                              reg,
                              (uint8_t)(value | mask));
}

static int icm42688_wait_reset_done(const IMUCommConfig *comm_cfg,
                                    const uint8_t dev_addr)
{
    for (uint8_t retry = 0; retry < ICM42688_RESET_POLL_RETRIES; ++retry)
    {
        uint8_t int_status = 0;

        /* The part may briefly NACK register reads while its soft reset is
         * still finishing; treat that like "not ready yet" and poll again. */
        if (icm42688_read_reg(comm_cfg,
                              dev_addr,
                              ICM42688_REG_INT_STATUS,
                              &int_status)
                == 0
            && (int_status & ICM42688_INT_STATUS_RESET_DONE) != 0)
        {
            return 0;
        }

        platformDelayMs(ICM42688_RESET_DELAY_MS);
    }

    return 2;
}

int icm42688_init(const IMUCommConfig *comm_cfg)
{
    uint8_t who_am_i = 0;
    uint8_t dev_addr = 0;
    int comm_ret = 0;
    const uint8_t pwr_mgmt0 =
        (uint8_t)((ICM42688_SENSOR_MODE_LOW_NOISE << ICM42688_PWR_MGMT0_GYRO_MODE_POS)
                  | (ICM42688_SENSOR_MODE_LOW_NOISE << ICM42688_PWR_MGMT0_ACCEL_MODE_POS));
    const uint8_t gyro_config0 =
        (uint8_t)((ICM42688_GYRO_FS_2000DPS << ICM42688_CONFIG_FS_POS)
                  | (ICM42688_ODR_100HZ << ICM42688_CONFIG_ODR_POS));
    const uint8_t accel_config0 =
        (uint8_t)((ICM42688_ACCEL_FS_16G << ICM42688_CONFIG_FS_POS)
                  | (ICM42688_ODR_100HZ << ICM42688_CONFIG_ODR_POS));

    if (comm_cfg == NULL)
    {
        return 1;
    }

    dev_addr = icm42688_get_dev_addr(comm_cfg);

    comm_ret = icm42688_comm_init(comm_cfg);

    /* Code 2 means the bus was already up with a matching configuration and
     * this call took its own reference, so a matching deinit is still owed. */
    if (comm_ret != 0 && comm_ret != 2)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to init imu communication bus.");
        return 2;
    }

    if (icm42688_read_reg(comm_cfg,
                          dev_addr,
                          ICM42688_REG_WHO_AM_I,
                          &who_am_i)
        != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to read WHO_AM_I.");
        icm42688_comm_deinit(comm_cfg);
        return 3;
    }

    if (who_am_i != ICM42688_WHO_AM_I_VALUE)
    {
        PLATFORM_LOGE(LOG_TAG, "Unexpected WHO_AM_I value: 0x%02X", who_am_i);
        icm42688_comm_deinit(comm_cfg);
        return 4;
    }

    if (icm42688_write_reg(comm_cfg,
                           dev_addr,
                           ICM42688_REG_DEVICE_CONFIG,
                           ICM42688_DEVICE_CONFIG_SOFT_RESET)
        != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to soft-reset icm42688.");
        icm42688_comm_deinit(comm_cfg);
        return 5;
    }

    platformDelayMs(ICM42688_RESET_DELAY_MS);

    if (icm42688_wait_reset_done(comm_cfg, dev_addr) != 0)
    {
        /* Not fatal on its own: the WHO_AM_I check already proved the bus is
         * alive, so warn and continue with configuration. */
        PLATFORM_LOGW(LOG_TAG, "Reset-done bit was not observed after soft reset.");
    }

    if (icm42688_write_reg(comm_cfg,
                           dev_addr,
                           ICM42688_REG_BANK_SEL,
                           ICM42688_BANK_SEL_USER0)
        != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to select user bank 0.");
        icm42688_comm_deinit(comm_cfg);
        return 5;
    }

    if (icm42688_set_reg_bits(comm_cfg,
                              dev_addr,
                              ICM42688_REG_INTF_CONFIG0,
                              ICM42688_INTF_CONFIG0_SENSOR_DATA_ENDIAN)
        != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to configure sensor data endianness.");
        icm42688_comm_deinit(comm_cfg);
        return 5;
    }

    /* The datasheet forbids any register write for 200 us after PWR_MGMT0 turns
     * the sensors on, so the mode register is written last and the settle delay
     * below covers that window. */
    if (icm42688_write_reg(comm_cfg,
                           dev_addr,
                           ICM42688_REG_GYRO_CONFIG0,
                           gyro_config0)
        || icm42688_write_reg(comm_cfg,
                              dev_addr,
                              ICM42688_REG_ACCEL_CONFIG0,
                              accel_config0)
        || icm42688_write_reg(comm_cfg,
                              dev_addr,
                              ICM42688_REG_PWR_MGMT0,
                              pwr_mgmt0))
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to configure icm42688 runtime registers.");
        icm42688_comm_deinit(comm_cfg);
        return 5;
    }

    platformDelayMs(ICM42688_STARTUP_SETTLE_MS);

    return 0;
}

void icm42688_deinit(const IMUCommConfig *comm_cfg)
{
    icm42688_comm_deinit(comm_cfg);
}

int icm42688_read_sample(const IMUCommConfig *comm_cfg,
                         ImuRawSample *sample)
{
    uint8_t raw[ICM42688_BURST_SIZE] = {0};
    uint8_t dev_addr = 0;

    if (comm_cfg == NULL || sample == NULL)
    {
        return 1;
    }

    dev_addr = icm42688_get_dev_addr(comm_cfg);

    if (icm42688_read_regs(comm_cfg,
                           dev_addr,
                           ICM42688_REG_TEMP_DATA,
                           raw,
                           sizeof(raw))
        != 0)
    {
        return 2;
    }

    const int16_t temp_raw = icm42688_combine_bytes(raw[0], raw[1]);
    const int16_t accel_x_raw = icm42688_combine_bytes(raw[2], raw[3]);
    const int16_t accel_y_raw = icm42688_combine_bytes(raw[4], raw[5]);
    const int16_t accel_z_raw = icm42688_combine_bytes(raw[6], raw[7]);
    const int16_t gyro_x_raw = icm42688_combine_bytes(raw[8], raw[9]);
    const int16_t gyro_y_raw = icm42688_combine_bytes(raw[10], raw[11]);
    const int16_t gyro_z_raw = icm42688_combine_bytes(raw[12], raw[13]);

    sample->timestamp_us = platformTimeNowUs();

    sample->accel_mps2[0] = ((float)accel_x_raw / (float)ICM42688_ACCEL_LSB_PER_G) * 9.80665f;
    sample->accel_mps2[1] = ((float)accel_y_raw / (float)ICM42688_ACCEL_LSB_PER_G) * 9.80665f;
    sample->accel_mps2[2] = ((float)accel_z_raw / (float)ICM42688_ACCEL_LSB_PER_G) * 9.80665f;

    sample->gyro_dps[0] = (float)gyro_x_raw / ICM42688_GYRO_LSB_PER_DPS;
    sample->gyro_dps[1] = (float)gyro_y_raw / ICM42688_GYRO_LSB_PER_DPS;
    sample->gyro_dps[2] = (float)gyro_z_raw / ICM42688_GYRO_LSB_PER_DPS;

    sample->temperature_c = (float)temp_raw / ICM42688_TEMP_LSB_PER_DEGC
        + ICM42688_TEMP_OFFSET_DEGC;

    /* The ICM-42688-P has no magnetometer and no barometer, so both monitor
     * gates must stay BLOCKED rather than error out. */
    sample->mag_raw[0] = 0;
    sample->mag_raw[1] = 0;
    sample->mag_raw[2] = 0;
    sample->mag_reachable = 0;
    sample->mag_valid = 0;
    sample->mag_overflow = 0;
    sample->mag_status_code = 0;
    sample->pressure_pa = 0.0f;
    sample->pressure_valid = 0;

    return 0;
}
