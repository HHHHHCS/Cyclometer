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
    GY91_REG_INT_PIN_CFG = 0x37,
    GY91_REG_USER_CTRL = 0x6A,
    GY91_REG_PWR_MGMT_1 = 0x6B,
    GY91_REG_PWR_MGMT_2 = 0x6C,
    GY91_REG_SMPLRT_DIV = 0x19,
    GY91_REG_CONFIG = 0x1A,
    GY91_REG_I2C_MST_CTRL = 0x24,
    GY91_REG_I2C_SLV0_ADDR = 0x25,
    GY91_REG_I2C_SLV0_REG = 0x26,
    GY91_REG_I2C_SLV0_CTRL = 0x27,
    GY91_REG_GYRO_CONFIG = 0x1B,
    GY91_REG_ACCEL_CONFIG = 0x1C,
    GY91_REG_ACCEL_CONFIG_2 = 0x1D,
    GY91_REG_EXT_SENS_DATA_00 = 0x49,
    GY91_REG_I2C_SLV0_DO = 0x63,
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

enum
{
    GY91_AK8963_I2C_ADDR = 0x0C,
    GY91_AK8963_REG_WIA = 0x00,
    GY91_AK8963_REG_ST1 = 0x02,
    GY91_AK8963_REG_HXL = 0x03,
    GY91_AK8963_REG_CNTL1 = 0x0A,
    GY91_AK8963_REG_CNTL2 = 0x0B,
    GY91_AK8963_WHO_AM_I = 0x48,
    GY91_AK8963_CNTL1_POWER_DOWN = 0x00,
    GY91_AK8963_CNTL1_CONTINUOUS_100HZ_16BIT = 0x16,
    GY91_AK8963_CNTL2_RESET = 0x01,
};

enum
{
    GY91_USER_CTRL_I2C_MST_EN = 0x20,
    GY91_INT_PIN_CFG_BYPASS_DIS = 0x00,
    GY91_I2C_MST_CLK_400KHZ = 0x0D,
    GY91_I2C_SLV_CTRL_EN = 0x80,
    GY91_I2C_READ_FLAG = 0x80,
    GY91_AK8963_SAMPLE_FRAME_SIZE = 8,
    GY91_AK8963_SAMPLE_READY = 0x01,
    GY91_AK8963_OVERFLOW = 0x08,
    GY91_AK8963_ST1_RETRY_COUNT = 2,
    GY91_AK8963_ST1_RETRY_DELAY_MS = 2,
    GY91_AK8963_PROOF_MIN_VALID_SAMPLES = 8,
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

typedef struct Gy91MagState
{
    uint8_t initialized;
    uint8_t reachable;
    uint8_t proof_logged;
    uint8_t proof_seeded;
    uint8_t proof_valid_samples;
    uint8_t proof_change_count;
    uint8_t sample_error_logged;
    int init_result;
    int64_t outcome_log_timestamp_us;
    int16_t proof_first_raw[3];
    int16_t proof_last_raw[3];
} Gy91MagState;

static Gy91BaroState g_gy91_baro_state = {0};
static Gy91MagState g_gy91_mag_state = {0};

static int gy91_mag_should_log_outcome(void)
{
    const int64_t now_us = platformTimeNowUs();

    if (g_gy91_mag_state.outcome_log_timestamp_us == 0
        || (now_us - g_gy91_mag_state.outcome_log_timestamp_us) >= 1000000)
    {
        g_gy91_mag_state.outcome_log_timestamp_us = now_us;
        return 1;
    }

    return 0;
}

static void gy91_mag_copy_raw(int16_t dest[3], const int16_t src[3])
{
    dest[0] = src[0];
    dest[1] = src[1];
    dest[2] = src[2];
}

static int gy91_mag_raw_changed(const int16_t lhs[3], const int16_t rhs[3])
{
    return lhs[0] != rhs[0]
        || lhs[1] != rhs[1]
        || lhs[2] != rhs[2];
}

static int gy91_mag_raw_is_nonzero(const int16_t raw[3])
{
    return raw[0] != 0 || raw[1] != 0 || raw[2] != 0;
}

static void gy91_mag_update_proof(const ImuRawSample *sample)
{
    if (sample == NULL
        || sample->mag_reachable == 0
        || sample->mag_valid == 0
        || sample->mag_status_code != 0
        || !gy91_mag_raw_is_nonzero(sample->mag_raw))
    {
        return;
    }

    if (!g_gy91_mag_state.proof_seeded)
    {
        gy91_mag_copy_raw(g_gy91_mag_state.proof_first_raw, sample->mag_raw);
        gy91_mag_copy_raw(g_gy91_mag_state.proof_last_raw, sample->mag_raw);
        g_gy91_mag_state.proof_seeded = 1;
        g_gy91_mag_state.proof_valid_samples = 1;
        return;
    }

    if (g_gy91_mag_state.proof_valid_samples < 255)
    {
        ++g_gy91_mag_state.proof_valid_samples;
    }

    if (gy91_mag_raw_changed(g_gy91_mag_state.proof_last_raw, sample->mag_raw)
        && g_gy91_mag_state.proof_change_count < 255)
    {
        ++g_gy91_mag_state.proof_change_count;
    }

    gy91_mag_copy_raw(g_gy91_mag_state.proof_last_raw, sample->mag_raw);

    if (!g_gy91_mag_state.proof_logged
        && g_gy91_mag_state.proof_valid_samples >= GY91_AK8963_PROOF_MIN_VALID_SAMPLES
        && g_gy91_mag_state.proof_change_count > 0
        && gy91_mag_raw_changed(g_gy91_mag_state.proof_first_raw,
                                g_gy91_mag_state.proof_last_raw))
    {
        PLATFORM_LOGI(LOG_TAG,
                      "magstab mag_code=%d mag_reachable=%u mag_valid=%u samples=%u changes=%u mag_raw_first=[%d,%d,%d] mag_raw_last=[%d,%d,%d]",
                      sample->mag_status_code,
                      (unsigned)sample->mag_reachable,
                      (unsigned)sample->mag_valid,
                      (unsigned)g_gy91_mag_state.proof_valid_samples,
                      (unsigned)g_gy91_mag_state.proof_change_count,
                      g_gy91_mag_state.proof_first_raw[0],
                      g_gy91_mag_state.proof_first_raw[1],
                      g_gy91_mag_state.proof_first_raw[2],
                      g_gy91_mag_state.proof_last_raw[0],
                      g_gy91_mag_state.proof_last_raw[1],
                      g_gy91_mag_state.proof_last_raw[2]);
        g_gy91_mag_state.proof_logged = 1;
    }
}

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

static int gy91_mag_slv0_disable(const IMUCommConfig *comm_cfg,
                                 const uint8_t imu_dev_addr)
{
    return gy91_write_reg(comm_cfg,
                          imu_dev_addr,
                          GY91_REG_I2C_SLV0_CTRL,
                          0x00);
}

static int gy91_mag_write_reg(const IMUCommConfig *comm_cfg,
                              const uint8_t imu_dev_addr,
                              const uint8_t reg,
                              const uint8_t value)
{
    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_I2C_SLV0_ADDR,
                       GY91_AK8963_I2C_ADDR)
        != 0)
    {
        return 1;
    }

    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_I2C_SLV0_REG,
                       reg)
        != 0)
    {
        return 2;
    }

    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_I2C_SLV0_DO,
                       value)
        != 0)
    {
        return 3;
    }

    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_I2C_SLV0_CTRL,
                       GY91_I2C_SLV_CTRL_EN | 0x01)
        != 0)
    {
        return 4;
    }

    platformDelayMs(10);
    (void)gy91_mag_slv0_disable(comm_cfg, imu_dev_addr);
    return 0;
}

static int gy91_mag_read_regs(const IMUCommConfig *comm_cfg,
                              const uint8_t imu_dev_addr,
                              const uint8_t reg,
                              uint8_t *buffer,
                              const uint32_t size)
{
    if (buffer == NULL || size == 0 || size > 24)
    {
        return 1;
    }

    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_I2C_SLV0_ADDR,
                       GY91_AK8963_I2C_ADDR | GY91_I2C_READ_FLAG)
        != 0)
    {
        return 2;
    }

    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_I2C_SLV0_REG,
                       reg)
        != 0)
    {
        return 3;
    }

    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_I2C_SLV0_CTRL,
                       (uint8_t)(GY91_I2C_SLV_CTRL_EN | size))
        != 0)
    {
        return 4;
    }

    platformDelayMs(10);

    if (gy91_read_regs(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_EXT_SENS_DATA_00,
                       buffer,
                       size)
        != 0)
    {
        (void)gy91_mag_slv0_disable(comm_cfg, imu_dev_addr);
        return 5;
    }

    (void)gy91_mag_slv0_disable(comm_cfg, imu_dev_addr);
    return 0;
}

static int gy91_mag_init(const IMUCommConfig *comm_cfg,
                         const uint8_t imu_dev_addr)
{
    uint8_t who_am_i = 0;

    g_gy91_mag_state = (Gy91MagState){0};

    /* The MPU-9250 auxiliary I2C master works regardless of whether the host
     * reaches the IMU over SPI or over the primary I2C bus, so do not gate
     * the AK8963 setup on the host bus type. */
    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_INT_PIN_CFG,
                       GY91_INT_PIN_CFG_BYPASS_DIS)
        != 0)
    {
        g_gy91_mag_state.init_result = 2;
        return 2;
    }

    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_USER_CTRL,
                       GY91_USER_CTRL_I2C_MST_EN)
        != 0)
    {
        g_gy91_mag_state.init_result = 3;
        return 3;
    }

    if (gy91_write_reg(comm_cfg,
                       imu_dev_addr,
                       GY91_REG_I2C_MST_CTRL,
                       GY91_I2C_MST_CLK_400KHZ)
        != 0)
    {
        g_gy91_mag_state.init_result = 4;
        return 4;
    }

    platformDelayMs(10);

    if (gy91_mag_read_regs(comm_cfg,
                           imu_dev_addr,
                           GY91_AK8963_REG_WIA,
                           &who_am_i,
                           1)
        != 0)
    {
        PLATFORM_LOGW(LOG_TAG, "AK8963 probe failed while reading WIA.");
        g_gy91_mag_state.init_result = 5;
        return 5;
    }

    if (who_am_i != GY91_AK8963_WHO_AM_I)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "AK8963 unexpected WIA value: 0x%02X.",
                      who_am_i);
        g_gy91_mag_state.init_result = 6;
        return 6;
    }

    if (gy91_mag_write_reg(comm_cfg,
                           imu_dev_addr,
                           GY91_AK8963_REG_CNTL2,
                           GY91_AK8963_CNTL2_RESET)
        != 0)
    {
        g_gy91_mag_state.init_result = 7;
        return 7;
    }

    platformDelayMs(10);

    if (gy91_mag_write_reg(comm_cfg,
                           imu_dev_addr,
                           GY91_AK8963_REG_CNTL1,
                           GY91_AK8963_CNTL1_POWER_DOWN)
        != 0)
    {
        g_gy91_mag_state.init_result = 8;
        return 8;
    }

    platformDelayMs(10);

    if (gy91_mag_write_reg(comm_cfg,
                           imu_dev_addr,
                           GY91_AK8963_REG_CNTL1,
                           GY91_AK8963_CNTL1_CONTINUOUS_100HZ_16BIT)
        != 0)
    {
        g_gy91_mag_state.init_result = 9;
        return 9;
    }

    platformDelayMs(10);

    g_gy91_mag_state.initialized = 1;
    g_gy91_mag_state.reachable = 1;
    g_gy91_mag_state.init_result = 0;
    PLATFORM_LOGI(LOG_TAG,
                  "AK8963 reachable via MPU9250 aux I2C (host=%s).",
                  comm_cfg->type == IMU_COMM_TYPE_I2C ? "I2C" : "SPI");
    return 0;
}

static void gy91_mag_deinit(void)
{
    g_gy91_mag_state = (Gy91MagState){0};
}

static int gy91_mag_read_sample(const IMUCommConfig *comm_cfg,
                                const uint8_t imu_dev_addr,
                                ImuRawSample *sample)
{
    uint8_t raw[GY91_AK8963_SAMPLE_FRAME_SIZE] = {0};
    uint32_t st1_retry = 0;

    if (sample == NULL)
    {
        return 1;
    }

    sample->mag_reachable = g_gy91_mag_state.reachable;
    sample->mag_valid = 0;
    sample->mag_overflow = 0;
    sample->mag_status_code = 0;
    sample->mag_raw[0] = 0;
    sample->mag_raw[1] = 0;
    sample->mag_raw[2] = 0;

    if (!g_gy91_mag_state.initialized)
    {
        sample->mag_status_code = (int8_t)g_gy91_mag_state.init_result;
        if (g_gy91_mag_state.init_result != 0
            && gy91_mag_should_log_outcome())
        {
            PLATFORM_LOGW(LOG_TAG,
                          "AK8963 init unavailable, code=%d.",
                          g_gy91_mag_state.init_result);
        }
        return g_gy91_mag_state.init_result != 0 ? g_gy91_mag_state.init_result : 2;
    }

    for (st1_retry = 0; st1_retry <= GY91_AK8963_ST1_RETRY_COUNT; ++st1_retry)
    {
        if (gy91_mag_read_regs(comm_cfg,
                               imu_dev_addr,
                               GY91_AK8963_REG_ST1,
                               raw,
                               sizeof(raw))
            != 0)
        {
            sample->mag_status_code = 3;
            return 3;
        }

        if ((raw[0] & GY91_AK8963_SAMPLE_READY) != 0)
        {
            break;
        }

        if (st1_retry < GY91_AK8963_ST1_RETRY_COUNT)
        {
            platformDelayMs(GY91_AK8963_ST1_RETRY_DELAY_MS);
        }
    }

    if ((raw[0] & GY91_AK8963_SAMPLE_READY) == 0)
    {
        sample->mag_status_code = 4;
        return 4;
    }

    sample->mag_raw[0] = gy91_read_s16_le(raw[1], raw[2]);
    sample->mag_raw[1] = gy91_read_s16_le(raw[3], raw[4]);
    sample->mag_raw[2] = gy91_read_s16_le(raw[5], raw[6]);
    sample->mag_overflow = (raw[7] & GY91_AK8963_OVERFLOW) != 0 ? 1U : 0U;
    sample->mag_valid = sample->mag_overflow == 0 ? 1U : 0U;
    sample->mag_status_code = sample->mag_valid ? 0 : 5;

    return sample->mag_valid ? 0 : 5;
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

    if (gy91_mag_init(comm_cfg, imu_dev_addr) != 0)
    {
        PLATFORM_LOGW(LOG_TAG,
                      "AK8963 magnetometer is not available on current bus mode/path. code=%d.",
                      g_gy91_mag_state.init_result);
    }

    return 0;
}

void gy91_deinit(const IMUCommConfig *comm_cfg)
{
    gy91_mag_deinit();
    gy91_baro_deinit();
    gy91_comm_deinit(comm_cfg);
}

int gy91_read_sample(const IMUCommConfig *comm_cfg,
                     ImuRawSample *sample)
{
    uint8_t raw[14] = {0};
    float pressure_pa = 0.0f;
    int mag_ret;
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

    mag_ret = gy91_mag_read_sample(comm_cfg, imu_dev_addr, sample);
    if (mag_ret == 0)
    {
        gy91_mag_update_proof(sample);

        if (g_gy91_mag_state.sample_error_logged)
        {
            g_gy91_mag_state.sample_error_logged = 0;
            g_gy91_mag_state.outcome_log_timestamp_us = 0;
        }
    }
    else if (g_gy91_mag_state.initialized
             && (!g_gy91_mag_state.sample_error_logged || gy91_mag_should_log_outcome()))
    {
        PLATFORM_LOGW(LOG_TAG,
                      "AK8963 sample unavailable, code=%d.",
                      mag_ret);
        g_gy91_mag_state.sample_error_logged = 1;
    }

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
