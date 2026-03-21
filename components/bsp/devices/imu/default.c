#include <stddef.h>

#include "imu/default.h"

#include "imu/gy91.h"
#include "imu/imu_cfg.h"

#include "platform_abstraction/platform_log.h"

#ifndef LOG_TAG
#define LOG_TAG ("imu_default")
#endif

static enum IMUCommConfigID g_active_comm_cfg_id = IMU_COMM_CFG_DEFAULT;
static uint8_t g_imu_initialized = 0;

static const IMUCommConfig *imuDefaultGetActiveCommCfg(void)
{
    return get_imu_comm_cfg_by_id(g_active_comm_cfg_id);
}

static const IMUCommConfig *imuDefaultGetSPIProbeCfg(
    const enum IMUSPIProbePolicyID probe_policy_id,
    enum IMUCommConfigID *cfg_id)
{
    const enum IMUCommConfigID resolved_cfg_id = get_imu_spi_probe_cfg_id(probe_policy_id);

    if (cfg_id != NULL)
    {
        *cfg_id = resolved_cfg_id;
    }

    return get_imu_comm_cfg_by_id(resolved_cfg_id);
}

int imu_default_init(void)
{
    int ret = 0;
    enum IMUCommConfigID primary_cfg_id = IMU_COMM_CFG_MAX;
    const IMUCommConfig *primary_cfg = imuDefaultGetSPIProbeCfg(
        IMU_SPI_PROBE_POLICY_PRIMARY,
        &primary_cfg_id);

    g_active_comm_cfg_id = IMU_COMM_CFG_DEFAULT;
    g_imu_initialized = 0;

    if (primary_cfg == NULL)
    {
        PLATFORM_LOGE(LOG_TAG, "Primary IMU SPI probe policy config is null.");
        return 1;
    }

    if (primary_cfg->type == IMU_COMM_TYPE_SPI)
    {
        PLATFORM_LOGI(LOG_TAG,
                      "IMU SPI auto-probe order: %s -> %s.",
                      get_imu_spi_probe_name(IMU_SPI_PROBE_POLICY_PRIMARY),
                      get_imu_spi_probe_name(IMU_SPI_PROBE_POLICY_SWAPPED_FALLBACK));
    }

    ret = gy91_init(primary_cfg);
    if (ret == 0)
    {
        g_active_comm_cfg_id = primary_cfg_id;
        g_imu_initialized = 1;
        return 0;
    }

    PLATFORM_LOGW(LOG_TAG,
                  "IMU probe %s failed, code=%d.",
                  get_imu_spi_probe_name(IMU_SPI_PROBE_POLICY_PRIMARY),
                  ret);

    if (primary_cfg->type == IMU_COMM_TYPE_SPI)
    {
        enum IMUCommConfigID fallback_cfg_id = IMU_COMM_CFG_MAX;
        const IMUCommConfig *fallback_cfg = imuDefaultGetSPIProbeCfg(
            IMU_SPI_PROBE_POLICY_SWAPPED_FALLBACK,
            &fallback_cfg_id);

        if (fallback_cfg != NULL)
        {
            if (fallback_cfg_id == primary_cfg_id)
            {
                PLATFORM_LOGE(LOG_TAG,
                              "IMU SPI fallback probe must differ from the first probe.");
                return ret;
            }

            PLATFORM_LOGW(LOG_TAG,
                          "Trying fallback IMU probe %s after %s failure."
                          " primary_code=%d.",
                          get_imu_spi_probe_name(IMU_SPI_PROBE_POLICY_SWAPPED_FALLBACK),
                          get_imu_spi_probe_name(IMU_SPI_PROBE_POLICY_PRIMARY),
                          ret);
            ret = gy91_init(fallback_cfg);
            if (ret == 0)
            {
                g_active_comm_cfg_id = fallback_cfg_id;
                g_imu_initialized = 1;
                PLATFORM_LOGW(LOG_TAG,
                              "Using fallback SPI pin map %s: MOSI=IO%d MISO=IO%d.",
                              get_imu_spi_probe_name(
                                  IMU_SPI_PROBE_POLICY_SWAPPED_FALLBACK),
                              fallback_cfg->spi_attr->bus_cfg.mosi_pin,
                              fallback_cfg->spi_attr->bus_cfg.miso_pin);
                return 0;
            }

            PLATFORM_LOGE(LOG_TAG,
                          "Fallback IMU probe %s failed, code=%d.",
                          get_imu_spi_probe_name(IMU_SPI_PROBE_POLICY_SWAPPED_FALLBACK),
                          ret);
        }
        else
        {
            PLATFORM_LOGE(LOG_TAG, "Fallback IMU SPI probe policy config is null.");
        }
    }

    return ret;
}

void imu_default_deinit(void)
{
    if (!g_imu_initialized)
    {
        return;
    }

    gy91_deinit(imuDefaultGetActiveCommCfg());
    g_imu_initialized = 0;
    g_active_comm_cfg_id = IMU_COMM_CFG_DEFAULT;
}

int imu_default_read_sample(ImuRawSample *sample)
{
    if (!g_imu_initialized)
    {
        return 1;
    }

    return gy91_read_sample(imuDefaultGetActiveCommCfg(), sample);
}
