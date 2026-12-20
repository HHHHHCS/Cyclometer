#include <stddef.h>

#include "imu/default.h"

#include "imu/gy91.h"
#include "imu/gy91_comm.h"
#include "imu/icm42688.h"
#include "imu/imu_cfg.h"

#include "platform_abstraction/platform_log.h"

#ifndef LOG_TAG
#define LOG_TAG ("imu_default")
#endif

/* WHO_AM_I lives at bank-0 register 0x75 on both the MPU-9250/MPU-9255 and the
 * ICM-42688-P, so one bus read is enough to pick the driver for a pin map. */
enum
{
    IMU_WHO_AM_I_REG = 0x75,
    IMU_WHO_AM_I_MPU9250 = 0x71,
    IMU_WHO_AM_I_MPU9255 = 0x73,
    IMU_WHO_AM_I_ICM42688 = 0x47,
    IMU_PROBE_CODE_WHO_AM_I_READ_FAILED = 5,
    IMU_PROBE_CODE_WHO_AM_I_UNKNOWN = 6,
};

enum IMUDriverKind
{
    IMU_DRIVER_NONE = 0,
    IMU_DRIVER_GY91,
    IMU_DRIVER_ICM42688,
};

static enum IMUCommConfigID g_active_comm_cfg_id = IMU_COMM_CFG_DEFAULT;
static enum IMUDriverKind g_active_driver = IMU_DRIVER_NONE;
static uint8_t g_imu_initialized = 0;

/* Board GY-91-socket communication is I2C (SDA=IO6, SCL=IO5, address 0x68);
 * the device fitted there currently answers as an ICM-42688-P (0x47) and is
 * dispatched by WHO_AM_I. The former SPI probes are deliberately not in the
 * default probe list: probing them would initialize SPI2 and steal the host
 * now owned by the TF card. */
typedef struct IMUProbeEntry
{
    enum IMUCommConfigID cfg_id;
    const char *name;
} IMUProbeEntry;

static const IMUProbeEntry g_imu_probe_list[] = {
    {IMU_COMM_CFG_I2C, "I2C"},
};

static const IMUCommConfig *imuDefaultGetActiveCommCfg(void)
{
    return get_imu_comm_cfg_by_id(g_active_comm_cfg_id);
}

/* Reads the shared WHO_AM_I register through the device-agnostic gy91 comm
 * layer so the pin map can be dispatched to the matching driver. */
static int imuDefaultReadWhoAmI(const IMUCommConfig *comm_cfg, uint8_t *who_am_i)
{
    uint8_t dev_addr = 0;
    int init_ret;
    int ret;

    if (comm_cfg == NULL || who_am_i == NULL)
    {
        return 1;
    }

    if (comm_cfg->type == IMU_COMM_TYPE_I2C)
    {
        dev_addr = comm_cfg->i2c_dev_addr;
    }

    init_ret = gy91_comm_init(comm_cfg);

    /* Code 2 means the bus was already initialized with a matching config and
     * this call took its own reference; the deinit below releases exactly it. */
    if (init_ret != 0 && init_ret != 2)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to init IMU bus for WHO_AM_I probe.");
        return 2;
    }

    ret = gy91_comm_read_regs(comm_cfg,
                              dev_addr,
                              IMU_WHO_AM_I_REG,
                              who_am_i,
                              1);
    gy91_comm_deinit(comm_cfg);

    return ret != 0 ? 3 : 0;
}

int imu_default_init(void)
{
    int ret = 1;
    const size_t probe_count = sizeof(g_imu_probe_list) / sizeof(g_imu_probe_list[0]);

    g_active_comm_cfg_id = IMU_COMM_CFG_DEFAULT;
    g_active_driver = IMU_DRIVER_NONE;
    g_imu_initialized = 0;

    for (size_t probe_idx = 0; probe_idx < probe_count; ++probe_idx)
    {
        const enum IMUCommConfigID probe_cfg_id = g_imu_probe_list[probe_idx].cfg_id;
        const char *probe_name = g_imu_probe_list[probe_idx].name;
        const IMUCommConfig *probe_cfg = get_imu_comm_cfg_by_id(probe_cfg_id);

        if (probe_cfg == NULL)
        {
            PLATFORM_LOGE(LOG_TAG,
                          "IMU probe %s config is unusable.",
                          probe_name);
            continue;
        }

        if (probe_cfg->type == IMU_COMM_TYPE_SPI && probe_cfg->spi_attr != NULL)
        {
            PLATFORM_LOGI(LOG_TAG,
                          "IMU SPI probe %s: SCLK=IO%d MOSI=IO%d MISO=IO%d CS=IO%d.",
                          probe_name,
                          probe_cfg->spi_attr->bus_cfg.sclk_pin,
                          probe_cfg->spi_attr->bus_cfg.mosi_pin,
                          probe_cfg->spi_attr->bus_cfg.miso_pin,
                          probe_cfg->spi_attr->dev_cfg.cs_pin);
        }
        else if (probe_cfg->type == IMU_COMM_TYPE_I2C && probe_cfg->i2c_attr != NULL)
        {
            PLATFORM_LOGI(LOG_TAG,
                          "IMU I2C probe %s: SDA=IO%d SCL=IO%d ADDR=0x%02X.",
                          probe_name,
                          probe_cfg->i2c_attr->port_cfg.sda_pin,
                          probe_cfg->i2c_attr->port_cfg.scl_pin,
                          probe_cfg->i2c_dev_addr);
        }
        else
        {
            PLATFORM_LOGE(LOG_TAG,
                          "IMU probe %s config is unusable.",
                          probe_name);
            continue;
        }

        uint8_t who_am_i = 0;
        enum IMUDriverKind probe_driver = IMU_DRIVER_NONE;

        if (imuDefaultReadWhoAmI(probe_cfg, &who_am_i) != 0)
        {
            ret = IMU_PROBE_CODE_WHO_AM_I_READ_FAILED;
        }
        else if (who_am_i == IMU_WHO_AM_I_MPU9250 || who_am_i == IMU_WHO_AM_I_MPU9255)
        {
            probe_driver = IMU_DRIVER_GY91;
            ret = gy91_init(probe_cfg);
        }
        else if (who_am_i == IMU_WHO_AM_I_ICM42688)
        {
            probe_driver = IMU_DRIVER_ICM42688;
            ret = icm42688_init(probe_cfg);
        }
        else
        {
            PLATFORM_LOGW(LOG_TAG,
                          "IMU probe %s returned unknown WHO_AM_I=0x%02X.",
                          probe_name,
                          who_am_i);
            ret = IMU_PROBE_CODE_WHO_AM_I_UNKNOWN;
        }

        if (ret == 0 && probe_driver != IMU_DRIVER_NONE)
        {
            g_active_comm_cfg_id = probe_cfg_id;
            g_active_driver = probe_driver;
            g_imu_initialized = 1;
            PLATFORM_LOGI(LOG_TAG,
                          "IMU pin map %s accepted, driver=%s.",
                          probe_name,
                          probe_driver == IMU_DRIVER_ICM42688 ? "ICM-42688-P"
                                                               : "GY-91");
            return 0;
        }

        /* gy91_init and icm42688_init already release exactly the bus
         * references they took on every one of their failure paths, so an
         * extra release here would drop a reference owned by another driver
         * that shares the bus. */
        if (probe_cfg->type == IMU_COMM_TYPE_SPI && probe_cfg->spi_attr != NULL)
        {
            PLATFORM_LOGW(LOG_TAG,
                          "IMU probe %s (SCLK=IO%d MOSI=IO%d MISO=IO%d CS=IO%d) failed, code=%d.",
                          probe_name,
                          probe_cfg->spi_attr->bus_cfg.sclk_pin,
                          probe_cfg->spi_attr->bus_cfg.mosi_pin,
                          probe_cfg->spi_attr->bus_cfg.miso_pin,
                          probe_cfg->spi_attr->dev_cfg.cs_pin,
                          ret);
        }
        else if (probe_cfg->type == IMU_COMM_TYPE_I2C && probe_cfg->i2c_attr != NULL)
        {
            PLATFORM_LOGW(LOG_TAG,
                          "IMU probe %s (SDA=IO%d SCL=IO%d ADDR=0x%02X) failed, code=%d.",
                          probe_name,
                          probe_cfg->i2c_attr->port_cfg.sda_pin,
                          probe_cfg->i2c_attr->port_cfg.scl_pin,
                          probe_cfg->i2c_dev_addr,
                          ret);
        }
        else
        {
            PLATFORM_LOGW(LOG_TAG,
                          "IMU probe %s failed, code=%d.",
                          probe_name,
                          ret);
        }
    }

    PLATFORM_LOGE(LOG_TAG, "All IMU pin map probes failed.");
    return ret;
}

void imu_default_deinit(void)
{
    if (!g_imu_initialized)
    {
        return;
    }

    if (g_active_driver == IMU_DRIVER_ICM42688)
    {
        icm42688_deinit(imuDefaultGetActiveCommCfg());
    }
    else if (g_active_driver == IMU_DRIVER_GY91)
    {
        gy91_deinit(imuDefaultGetActiveCommCfg());
    }

    g_imu_initialized = 0;
    g_active_driver = IMU_DRIVER_NONE;
    g_active_comm_cfg_id = IMU_COMM_CFG_DEFAULT;
}

int imu_default_read_sample(ImuRawSample *sample)
{
    if (!g_imu_initialized)
    {
        return 1;
    }

    if (g_active_driver == IMU_DRIVER_ICM42688)
    {
        return icm42688_read_sample(imuDefaultGetActiveCommCfg(), sample);
    }

    if (g_active_driver != IMU_DRIVER_GY91)
    {
        return 1;
    }

    return gy91_read_sample(imuDefaultGetActiveCommCfg(), sample);
}
