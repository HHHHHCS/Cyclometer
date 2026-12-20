#include "attitude/imu_monitor.h"
#include "hmi/hmi_monitor.h"
#include "location/gnss_monitor.h"
#include "navigation/offline_map_service.h"
#include "navigation/navigation_state_service.h"
#include "power_monitor/power_monitor.h"
#include "buzzer/buzzer.h"
#include "power.h"
#include "ride/odo_trip_service.h"
#include "sdcard.h"
#include "sensors.h"
#include "storage.h"

#include "platform_abstraction/platform_log.h"
#include "platform_abstraction/platform_time.h"

namespace
{
constexpr char kMainLogTag[] = "main";
constexpr uint32_t kSupervisorIntervalMs = 1000;

bool boardInit()
{
    if (storage_dev_init(STORAGE_DEV_0) != 0)
    {
        return false;
    }

    /* The SD card and the battery ADC are optional peripherals: a missing or
     * not-yet-inserted card, or a battery pin without an ADC channel, must not
     * stop the boot (the Octal-PSRAM wiring guard rejects the recorded SD pins
     * on this module). Both are initialized best-effort and only warn, which
     * matches the appsInit() failure policy. */
    if (sdcardInit() != SDCARD_OK)
    {
        PLATFORM_LOGW(kMainLogTag, "SD card is not available during startup.");
    }

    if (powerInit() != POWER_OK)
    {
        PLATFORM_LOGW(kMainLogTag,
                      "Battery ADC/charge status is not fully available during startup.");
    }

    /* The buzzer is an optional output peripheral as well: a failed LEDC
     * bring-up only warns and never stops boot. */
    if (buzzerInit() != BUZZER_OK)
    {
        PLATFORM_LOGW(kMainLogTag,
                      "Buzzer is not available during startup.");
    }

    return true;
}

bool appsInit()
{
    Power::PowerMonitor &power_monitor = Power::PowerMonitor::instance();
    Location::GNSSMonitor &gnss_monitor = Location::GNSSMonitor::instance();
    Attitude::ImuMonitor &imu_monitor = Attitude::ImuMonitor::instance();
    Navigation::NavigationStateService &navigation_service =
        Navigation::NavigationStateService::instance();
    Ride::OdoTripService &odo_trip_service = Ride::OdoTripService::instance();
    Navigation::OfflineMapService &offline_map_service = Navigation::OfflineMapService::instance();
    Hmi::HmiMonitor &hmi_monitor = Hmi::HmiMonitor::instance();

    const bool power_running = power_monitor.isRunning();
    const bool gnss_ready = gnss_monitor.isReady();
    const bool imu_running = imu_monitor.isRunning();
    const bool navigation_running = navigation_service.isRunning();
    const bool odo_trip_running = odo_trip_service.isRunning();
    const bool offline_map_running = offline_map_service.isRunning();
    const Navigation::OfflineMapPackageStatus offline_map_package_status =
        offline_map_service.getPackageStatus();
    const bool hmi_running = hmi_monitor.isRunning();

    if (!power_running)
    {
        PLATFORM_LOGW(kMainLogTag, "Power monitor is not running during startup.");
    }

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

    return power_running && gnss_ready && imu_running && offline_map_running && navigation_running
        && odo_trip_running && hmi_running;
}

void runSupervisorLoop()
{
    while (true)
    {
        if (!Power::PowerMonitor::instance().isRunning())
        {
            PLATFORM_LOGW(kMainLogTag, "Power monitor is not running.");
        }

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
