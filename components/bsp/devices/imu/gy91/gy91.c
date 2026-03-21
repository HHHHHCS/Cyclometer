#include <stddef.h>

#include "imu/gy91.h"

#include "imu/gy91_comm.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

#ifndef LOG_TAG
#define LOG_TAG ("gy91")
#endif

enum
{
    GY91_REG_WHO_AM_I = 0x75,
    GY91_REG_PWR_MGMT_1 = 0x6B,
    GY91_REG_PWR_MGMT_2 = 0x6C,
    GY91_REG_SMPLRT_DIV = 0x19,
    GY91_REG_CONFIG = 0x1A,
    GY91_REG_GYRO_CONFIG = 0x1B,
    GY91_REG_ACCEL_CONFIG = 0x1C,
    GY91_REG_ACCEL_CONFIG_2 = 0x1D,
    GY91_REG_ACCEL_XOUT_H = 0x3B,
};

enum
{
    GY91_WHO_AM_I_MPU9250 = 0x71,
    GY91_WHO_AM_I_MPU9255 = 0x73,
};

enum
{
    GY91_BARO_REG_CALIB_START = 0x88,
    GY91_BARO_REG_CHIP_ID = 0xD0,
    GY91_BARO_REG_CONFIG = 0xF5,
    GY91_BARO_REG_CTRL_MEAS = 0xF4,
    GY91_BARO_REG_PRESS_MSB = 0xF7,
    GY91_BARO_CHIP_ID_BMP280 = 0x58,
    GY91_BARO_CHIP_ID_BME280 = 0x60,
    GY91_BARO_I2C_ADDR_0 = 0x76,
    GY91_BARO_I2C_ADDR_1 = 0x77,
    GY91_BARO_CALIB_SIZE = 24,
};

typedef struct Gy91BaroCalibration
{
    uint16_t dig_t1;
    int16_t dig_t2;
    int16_t dig_t3;
    uint16_t dig_p1;
    int16_t dig_p2;
    int16_t dig_p3;
    int16_t dig_p4;
    int16_t dig_p5;
    int16_t dig_p6;
    int16_t dig_p7;
    int16_t dig_p8;
    int16_t dig_p9;
} Gy91BaroCalibration;

typedef struct Gy91BaroState
{
    uint8_t initialized;
    uint8_t pressure_read_error_logged;
    uint8_t baro_addr;
    uint8_t chip_id;
    Gy91BaroCalibration calibration;
} Gy91BaroState;

static Gy91BaroState g_gy91_baro_state = {0};

static int16_t gy91_combine_bytes(const uint8_t high, const uint8_t low)
{
    return (int16_t)(((uint16_t)high << 8) | low);
}

static uint16_t gy91_read_u16_le(const uint8_t lsb, const uint8_t msb)
{
    return (uint16_t)(((uint16_t)msb << 8) | lsb);
}

static int16_t gy91_read_s16_le(const uint8_t lsb, const uint8_t msb)
{
    return (int16_t)gy91_read_u16_le(lsb, msb);
}

static uint8_t gy91_get_imu_dev_addr(const IMUCommConfig *comm_cfg)
{
    if (comm_cfg->type == IMU_COMM_TYPE_I2C)
    {
        return comm_cfg->i2c_dev_addr;
    }

    return 0;
}

static int gy91_write_reg(const IMUCommConfig *comm_cfg,
                          const uint8_t dev_addr,
                          const uint8_t reg,
                          const uint8_t value)
{
    return gy91_comm_write_regs(comm_cfg,
                                dev_addr,
                                reg,
                                &value,
                                1);
}

static int gy91_read_regs(const IMUCommConfig *comm_cfg,
                          const uint8_t dev_addr,
                          const uint8_t reg,
                          uint8_t *buffer,
                          const uint32_t buffer_size)
{
    return gy91_comm_read_regs(comm_cfg,
                               dev_addr,
                               reg,
                               buffer,
                               buffer_size);
}

static int gy91_read_reg(const IMUCommConfig *comm_cfg,
                         const uint8_t dev_addr,
                         const uint8_t reg,
                         uint8_t *value)
{
    return gy91_read_regs(comm_cfg, dev_addr, reg, value, 1);
}

static int gy91_baro_is_supported_chip(const uint8_t chip_id)
{
    return chip_id == GY91_BARO_CHIP_ID_BMP280
        || chip_id == GY91_BARO_CHIP_ID_BME280;
}

static int gy91_baro_read_calibration(const IMUCommConfig *comm_cfg,
                                      const uint8_t baro_addr,
                                      Gy91BaroCalibration *calibration)
{
    uint8_t calib_raw[GY91_BARO_CALIB_SIZE] = {0};

    if (calibration == NULL)
    {
        return 1;
    }

    if (gy91_read_regs(comm_cfg,
                       baro_addr,
                       GY91_BARO_REG_CALIB_START,
                       calib_raw,
                       sizeof(calib_raw))
        != 0)
    {
        return 2;
    }

    calibration->dig_t1 = gy91_read_u16_le(calib_raw[0], calib_raw[1]);
    calibration->dig_t2 = gy91_read_s16_le(calib_raw[2], calib_raw[3]);
    calibration->dig_t3 = gy91_read_s16_le(calib_raw[4], calib_raw[5]);

    calibration->dig_p1 = gy91_read_u16_le(calib_raw[6], calib_raw[7]);
    calibration->dig_p2 = gy91_read_s16_le(calib_raw[8], calib_raw[9]);
    calibration->dig_p3 = gy91_read_s16_le(calib_raw[10], calib_raw[11]);
    calibration->dig_p4 = gy91_read_s16_le(calib_raw[12], calib_raw[13]);
    calibration->dig_p5 = gy91_read_s16_le(calib_raw[14], calib_raw[15]);
    calibration->dig_p6 = gy91_read_s16_le(calib_raw[16], calib_raw[17]);
    calibration->dig_p7 = gy91_read_s16_le(calib_raw[18], calib_raw[19]);
    calibration->dig_p8 = gy91_read_s16_le(calib_raw[20], calib_raw[21]);
    calibration->dig_p9 = gy91_read_s16_le(calib_raw[22], calib_raw[23]);

    return 0;
}

static int gy91_baro_configure_runtime(const IMUCommConfig *comm_cfg,
                                       const uint8_t baro_addr)
{
    if (gy91_write_reg(comm_cfg, baro_addr, GY91_BARO_REG_CONFIG, 0x10) != 0)
    {
        return 1;
    }

    if (gy91_write_reg(comm_cfg, baro_addr, GY91_BARO_REG_CTRL_MEAS, 0x33) != 0)
    {
        return 2;
    }

    return 0;
}

static int gy91_baro_init(const IMUCommConfig *comm_cfg)
{
    static const uint8_t kAddressCandidates[] = {
        GY91_BARO_I2C_ADDR_0,
        GY91_BARO_I2C_ADDR_1,
    };

    uint8_t chip_id = 0;
    uint8_t detected_addr = 0;
    size_t address_index;

    g_gy91_baro_state.initialized = 0;
    g_gy91_baro_state.pressure_read_error_logged = 0;
    g_gy91_baro_state.baro_addr = 0;
    g_gy91_baro_state.chip_id = 0;

    if (comm_cfg->type != IMU_COMM_TYPE_I2C)
    {
        return 1;
    }

    for (address_index = 0;
         address_index < (sizeof(kAddressCandidates) / sizeof(kAddressCandidates[0]));
         ++address_index)
    {
        if (gy91_read_reg(comm_cfg,
                          kAddressCandidates[address_index],
                          GY91_BARO_REG_CHIP_ID,
                          &chip_id)
            != 0)
        {
            continue;
        }

        if (gy91_baro_is_supported_chip(chip_id))
        {
            detected_addr = kAddressCandidates[address_index];
            break;
        }
    }

    if (detected_addr == 0)
    {
        return 2;
    }

    if (gy91_baro_read_calibration(comm_cfg,
                                   detected_addr,
                                   &g_gy91_baro_state.calibration)
        != 0)
    {
        return 3;
    }

    if (gy91_baro_configure_runtime(comm_cfg, detected_addr) != 0)
    {
        return 4;
    }

    g_gy91_baro_state.initialized = 1;
    g_gy91_baro_state.baro_addr = detected_addr;
    g_gy91_baro_state.chip_id = chip_id;
    PLATFORM_LOGI(LOG_TAG,
                  "Barometer detected chip=0x%02X addr=0x%02X.",
                  chip_id,
                  detected_addr);
    return 0;
}

static void gy91_baro_deinit(void)
{
    g_gy91_baro_state.initialized = 0;
    g_gy91_baro_state.pressure_read_error_logged = 0;
    g_gy91_baro_state.baro_addr = 0;
    g_gy91_baro_state.chip_id = 0;
}

static int gy91_baro_read_pressure_pa(const IMUCommConfig *comm_cfg,
                                      float *pressure_pa)
{
    uint8_t raw[6] = {0};
    uint32_t adc_press;
    uint32_t adc_temp;

    double var1;
    double var2;
    double t_fine;
    double pressure;
    const Gy91BaroCalibration *calib = &g_gy91_baro_state.calibration;

    if (pressure_pa == NULL)
    {
        return 1;
    }

    if (!g_gy91_baro_state.initialized)
    {
        return 2;
    }

    if (gy91_read_regs(comm_cfg,
                       g_gy91_baro_state.baro_addr,
                       GY91_BARO_REG_PRESS_MSB,
                       raw,
                       sizeof(raw))
        != 0)
    {
        return 3;
    }

    adc_press = ((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | ((uint32_t)raw[2] >> 4);
    adc_temp = ((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | ((uint32_t)raw[5] >> 4);

    if (adc_press == 0x80000 || adc_temp == 0x80000)
    {
        return 4;
    }

    var1 = ((double)adc_temp / 16384.0 - (double)calib->dig_t1 / 1024.0) * (double)calib->dig_t2;
    var2 = ((double)adc_temp / 131072.0 - (double)calib->dig_t1 / 8192.0);
    var2 = var2 * var2 * (double)calib->dig_t3;
    t_fine = var1 + var2;

    var1 = t_fine / 2.0 - 64000.0;
    var2 = var1 * var1 * (double)calib->dig_p6 / 32768.0;
    var2 = var2 + var1 * (double)calib->dig_p5 * 2.0;
    var2 = var2 / 4.0 + (double)calib->dig_p4 * 65536.0;

    var1 = ((double)calib->dig_p3 * var1 * var1 / 524288.0
            + (double)calib->dig_p2 * var1)
           / 524288.0;
    var1 = (1.0 + var1 / 32768.0) * (double)calib->dig_p1;

    if (var1 == 0.0)
    {
        return 5;
    }

    pressure = 1048576.0 - (double)adc_press;
    pressure = (pressure - var2 / 4096.0) * 6250.0 / var1;

    var1 = (double)calib->dig_p9 * pressure * pressure / 2147483648.0;
    var2 = pressure * (double)calib->dig_p8 / 32768.0;
    pressure = pressure + (var1 + var2 + (double)calib->dig_p7) / 16.0;

    *pressure_pa = (float)pressure;
    return 0;
}

int gy91_init(const IMUCommConfig *comm_cfg)
{
    int init_ret;
    uint8_t who_am_i = 0;
    const uint8_t imu_dev_addr = gy91_get_imu_dev_addr(comm_cfg);

    if (comm_cfg == NULL)
    {
        return 1;
    }

    init_ret = gy91_comm_init(comm_cfg);
    if (init_ret != 0 && init_ret != 2)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to init imu communication bus.");
        return 2;
    }

    if (gy91_read_reg(comm_cfg, imu_dev_addr, GY91_REG_WHO_AM_I, &who_am_i) != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to read WHO_AM_I.");
        gy91_comm_deinit(comm_cfg);
        return 3;
    }

    if (who_am_i != GY91_WHO_AM_I_MPU9250 && who_am_i != GY91_WHO_AM_I_MPU9255)
    {
        PLATFORM_LOGE(LOG_TAG, "Unexpected WHO_AM_I value: 0x%02X", who_am_i);
        gy91_comm_deinit(comm_cfg);
        return 4;
    }

    if (gy91_write_reg(comm_cfg, imu_dev_addr, GY91_REG_PWR_MGMT_1, 0x80) != 0)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to reset gy91.");
        gy91_comm_deinit(comm_cfg);
        return 5;
    }

    platformDelayMs(100);

    if (gy91_write_reg(comm_cfg, imu_dev_addr, GY91_REG_PWR_MGMT_1, 0x01)
        || gy91_write_reg(comm_cfg, imu_dev_addr, GY91_REG_PWR_MGMT_2, 0x00)
        || gy91_write_reg(comm_cfg, imu_dev_addr, GY91_REG_CONFIG, 0x03)
        || gy91_write_reg(comm_cfg, imu_dev_addr, GY91_REG_SMPLRT_DIV, 0x09)
        || gy91_write_reg(comm_cfg, imu_dev_addr, GY91_REG_GYRO_CONFIG, 0x00)
        || gy91_write_reg(comm_cfg, imu_dev_addr, GY91_REG_ACCEL_CONFIG, 0x00)
        || gy91_write_reg(comm_cfg, imu_dev_addr, GY91_REG_ACCEL_CONFIG_2, 0x03))
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to configure gy91 runtime registers.");
        gy91_comm_deinit(comm_cfg);
        return 5;
    }

    if (gy91_baro_init(comm_cfg) != 0)
    {
        PLATFORM_LOGW(LOG_TAG, "GY-91 barometer is not available on current bus mode.");
    }

    return 0;
}

void gy91_deinit(const IMUCommConfig *comm_cfg)
{
    gy91_baro_deinit();
    gy91_comm_deinit(comm_cfg);
}

int gy91_read_sample(const IMUCommConfig *comm_cfg,
                     ImuRawSample *sample)
{
    uint8_t raw[14] = {0};
    float pressure_pa = 0.0f;
    int pressure_ret;
    const uint8_t imu_dev_addr = gy91_get_imu_dev_addr(comm_cfg);

    if (comm_cfg == NULL || sample == NULL)
    {
        return 1;
    }

    if (gy91_read_regs(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_ACCEL_XOUT_H,
                       raw,
                       sizeof(raw))
        != 0)
    {
        return 2;
    }

    const int16_t accel_x_raw = gy91_combine_bytes(raw[0], raw[1]);
    const int16_t accel_y_raw = gy91_combine_bytes(raw[2], raw[3]);
    const int16_t accel_z_raw = gy91_combine_bytes(raw[4], raw[5]);
    const int16_t temp_raw = gy91_combine_bytes(raw[6], raw[7]);
    const int16_t gyro_x_raw = gy91_combine_bytes(raw[8], raw[9]);
    const int16_t gyro_y_raw = gy91_combine_bytes(raw[10], raw[11]);
    const int16_t gyro_z_raw = gy91_combine_bytes(raw[12], raw[13]);

    sample->timestamp_us = platformTimeNowUs();
    sample->accel_mps2[0] = ((float)accel_x_raw / 16384.0f) * 9.80665f;
    sample->accel_mps2[1] = ((float)accel_y_raw / 16384.0f) * 9.80665f;
    sample->accel_mps2[2] = ((float)accel_z_raw / 16384.0f) * 9.80665f;

    sample->gyro_dps[0] = (float)gyro_x_raw / 131.0f;
    sample->gyro_dps[1] = (float)gyro_y_raw / 131.0f;
    sample->gyro_dps[2] = (float)gyro_z_raw / 131.0f;

    sample->temperature_c = (float)temp_raw / 333.87f + 21.0f;

    pressure_ret = gy91_baro_read_pressure_pa(comm_cfg, &pressure_pa);
    if (pressure_ret == 0)
    {
        sample->pressure_pa = pressure_pa;
        sample->pressure_valid = 1;

        if (g_gy91_baro_state.pressure_read_error_logged)
        {
            PLATFORM_LOGI(LOG_TAG, "Barometer read recovered.");
            g_gy91_baro_state.pressure_read_error_logged = 0;
        }
    }
    else
    {
        sample->pressure_pa = 0.0f;
        sample->pressure_valid = 0;

        if (g_gy91_baro_state.initialized
            && !g_gy91_baro_state.pressure_read_error_logged)
        {
            PLATFORM_LOGW(LOG_TAG,
                          "Barometer read failed, code=%d.",
                          pressure_ret);
            g_gy91_baro_state.pressure_read_error_logged = 1;
        }
    }

    return 0;
}
