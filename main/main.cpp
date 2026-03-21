#include <optional>

#include "attitude/imu_monitor.h"
#include "hmi/hmi_monitor.h"
#include "location/gnss_monitor.h"
#include "navigation/offline_map_service.h"
#include "navigation/navigation_state_service.h"
#include "ride/odo_trip_service.h"
#include "storage.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

namespace
{
constexpr char kMainLogTag[] = "main";
constexpr uint32_t kSupervisorIntervalMs = 1000;

bool boardInit()
{
    return storage_dev_init(STORAGE_DEV_0) == 0;
}

bool appsInit()
{
    Location::GNSSMonitor &gnss_monitor = Location::GNSSMonitor::instance();
    Attitude::ImuMonitor &imu_monitor = Attitude::ImuMonitor::instance();
    Navigation::NavigationStateService &navigation_service =
        Navigation::NavigationStateService::instance();
    Ride::OdoTripService &odo_trip_service = Ride::OdoTripService::instance();
    Navigation::OfflineMapService &offline_map_service = Navigation::OfflineMapService::instance();
    Hmi::HmiMonitor &hmi_monitor = Hmi::HmiMonitor::instance();

    const bool gnss_ready = gnss_monitor.isReady();
    const bool imu_running = imu_monitor.isRunning();
    const bool navigation_running = navigation_service.isRunning();
    const bool odo_trip_running = odo_trip_service.isRunning();
    const bool offline_map_running = offline_map_service.isRunning();
    const Navigation::OfflineMapPackageStatus offline_map_package_status =
        offline_map_service.getPackageStatus();
    const bool hmi_running = hmi_monitor.isRunning();

    if (!gnss_ready)
    {
        PLATFORM_LOGW(kMainLogTag, "GNSS monitor is not ready during startup.");
    }

    if (!imu_running)
    {
        PLATFORM_LOGW(kMainLogTag, "IMU monitor is not running during startup.");
    }

    if (!offline_map_running)
    {
        PLATFORM_LOGW(kMainLogTag, "Offline map service is not running during startup.");
    }
    else if (offline_map_package_status != Navigation::OfflineMapPackageStatus::READY)
    {
        switch (offline_map_package_status)
        {
            case Navigation::OfflineMapPackageStatus::PACKAGE_MISSING:
            {
                PLATFORM_LOGW(kMainLogTag, "Offline map package is missing during startup.");
                break;
            }
            case Navigation::OfflineMapPackageStatus::PACKAGE_INVALID:
            {
                PLATFORM_LOGW(kMainLogTag, "Offline map package is invalid during startup.");
                break;
            }
            case Navigation::OfflineMapPackageStatus::PACKAGE_CORRUPT:
            {
                PLATFORM_LOGW(kMainLogTag, "Offline map package is corrupt during startup.");
                break;
            }
            case Navigation::OfflineMapPackageStatus::READY:
            default:
            {
                break;
            }
        }
    }

    if (!navigation_running)
    {
        PLATFORM_LOGW(kMainLogTag, "Navigation service is not running during startup.");
    }

    if (!odo_trip_running)
    {
        PLATFORM_LOGW(kMainLogTag, "ODO/TRIP service is not running during startup.");
    }

    if (!hmi_running)
    {
        PLATFORM_LOGW(kMainLogTag, "HMI monitor is not running during startup.");
    }

    return gnss_ready && imu_running && offline_map_running && navigation_running && odo_trip_running
        && hmi_running;
}

void runSupervisorLoop()
{
    while (true)
    {
        const std::optional<Attitude::ImuData> imu_data =
            Attitude::ImuMonitor::instance().getLatestData();

        if (!Location::GNSSMonitor::instance().isReady())
        {
            PLATFORM_LOGW(kMainLogTag, "GNSS monitor is not ready.");
        }

        if (!Attitude::ImuMonitor::instance().isRunning())
        {
            PLATFORM_LOGW(kMainLogTag, "IMU monitor is not running.");
        }

        if (!Hmi::HmiMonitor::instance().isRunning())
        {
            PLATFORM_LOGW(kMainLogTag, "HMI monitor is not running.");
        }

        if (imu_data.has_value())
        {
            if (imu_data->pressure_valid)
            {
                PLATFORM_LOGI(kMainLogTag,
                              "IMU ACCEL[x=%.3f,y=%.3f,z=%.3f] GYRO[x=%.3f,y=%.3f,z=%.3f] TEMP=%.2f PRES=%.2fPa",
                              imu_data->acceleration_mps2[0],
                              imu_data->acceleration_mps2[1],
                              imu_data->acceleration_mps2[2],
                              imu_data->angular_velocity_dps[0],
                              imu_data->angular_velocity_dps[1],
                              imu_data->angular_velocity_dps[2],
                              imu_data->temperature_c,
                              imu_data->pressure_pa);
            }
            else
            {
                PLATFORM_LOGI(kMainLogTag,
                              "IMU ACCEL[x=%.3f,y=%.3f,z=%.3f] GYRO[x=%.3f,y=%.3f,z=%.3f] TEMP=%.2f PRES=N/A",
                              imu_data->acceleration_mps2[0],
                              imu_data->acceleration_mps2[1],
                              imu_data->acceleration_mps2[2],
                              imu_data->angular_velocity_dps[0],
                              imu_data->angular_velocity_dps[1],
                              imu_data->angular_velocity_dps[2],
                              imu_data->temperature_c);
            }
        }
        else
        {
            PLATFORM_LOGW(kMainLogTag, "IMU sample is not available yet.");
        }

        platformDelayMs(kSupervisorIntervalMs);
    }
}
}  // namespace

extern "C" void app_main(void)
{
    PLATFORM_LOGI(kMainLogTag, "System booting.");
    if (!boardInit())
    {
        PLATFORM_LOGE(kMainLogTag, "Board initialization failed.");
        while (true)
        {
            platformDelayMs(kSupervisorIntervalMs);
        }
    }

    if (!appsInit())
    {
        PLATFORM_LOGW(kMainLogTag, "One or more app modules failed to start correctly.");
    }

    PLATFORM_LOGI(kMainLogTag, "System started.");
    runSupervisorLoop();
}
