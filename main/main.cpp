#include "attitude/imu_monitor.h"
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS)
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif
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

#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS)
struct TaskTimeSnapshot
{
    TaskStatus_t tasks[48];
    UBaseType_t count;
};

void takeTaskTimeSnapshot(TaskTimeSnapshot *snapshot)
{
    snapshot->count = uxTaskGetSystemState(snapshot->tasks, 48, nullptr);
}

void logIdleRuntimeWindow()
{
    static TaskTimeSnapshot previous = {};
    static TaskTimeSnapshot current = {};
    static TickType_t previous_tick = 0;
    static bool have_previous = false;

    takeTaskTimeSnapshot(&current);
    const TickType_t now_tick = xTaskGetTickCount();
    if (!have_previous)
    {
        previous = current;
        previous_tick = now_tick;
        have_previous = true;
        return;
    }

    if ((now_tick - previous_tick) * portTICK_PERIOD_MS < 10000)
    {
        return;
    }

    uint32_t idle_delta_us = 0;
    uint32_t total_delta_us = 0;
    for (UBaseType_t i = 0; i < current.count; ++i)
    {
        uint32_t previous_counter = 0;
        for (UBaseType_t j = 0; j < previous.count; ++j)
        {
            if (previous.tasks[j].xTaskNumber == current.tasks[i].xTaskNumber)
            {
                previous_counter = previous.tasks[j].ulRunTimeCounter;
                break;
            }
        }
        const uint32_t delta_us = current.tasks[i].ulRunTimeCounter - previous_counter;
        total_delta_us += delta_us;
        if (std::strstr(current.tasks[i].pcTaskName, "IDLE") != nullptr)
        {
            idle_delta_us += delta_us;
        }
    }

    const uint32_t elapsed_ms =
        static_cast<uint32_t>((now_tick - previous_tick) * portTICK_PERIOD_MS);
    const float idle_percent =
        total_delta_us == 0 ? 0.0f
                            : 100.0f * static_cast<float>(idle_delta_us)
                                  / static_cast<float>(total_delta_us);
    PLATFORM_LOGI("idle_probe",
                  "IDLE_WINDOW elapsed_ms=%u idle_us=%u total_task_us=%u idle_pct=%.1f",
                  static_cast<unsigned>(elapsed_ms), static_cast<unsigned>(idle_delta_us),
                  static_cast<unsigned>(total_delta_us), idle_percent);

    for (UBaseType_t i = 0; i < current.count; ++i)
    {
        uint32_t previous_counter = 0;
        for (UBaseType_t j = 0; j < previous.count; ++j)
        {
            if (previous.tasks[j].xTaskNumber == current.tasks[i].xTaskNumber)
            {
                previous_counter = previous.tasks[j].ulRunTimeCounter;
                break;
            }
        }
        const uint32_t delta_us = current.tasks[i].ulRunTimeCounter - previous_counter;
        if (delta_us > 0)
        {
            PLATFORM_LOGI("idle_probe",
                          "TASK_CPU name=%s us=%u pct=%.2f",
                          current.tasks[i].pcTaskName,
                          static_cast<unsigned>(delta_us),
                          total_delta_us == 0
                              ? 0.0f
                              : 100.0f * static_cast<float>(delta_us)
                                    / static_cast<float>(total_delta_us));
        }
    }

    previous = current;
    previous_tick = now_tick;
}
#endif

bool boardInit()
{
    if (storage_dev_init(STORAGE_DEV_0) != 0)
    {
        return false;
    }

    /* The TF card is wired for SPI on IO38-IO41 (devices/sdcard) and owns
     * SPI2. GY-91 now uses the I2C1 bus (SDA=IO6/SCL=IO5) and the ST7789 uses
     * SPI3, so SPI2 is free for the card. The card and the battery ADC/buzzer
     * remain optional: a missing or unresponsive card only warns and never
     * stops boot. sdcardInit() only mounts the filesystem; it does not write
     * or format the card (format_if_mount_failed is false). */
    if (sdcardInit() != SDCARD_OK)
    {
        PLATFORM_LOGW(kMainLogTag, "TF card is not available during startup.");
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
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS)
        logIdleRuntimeWindow();
#endif
        /* Runtime TF-card hot-plug: polls card presence while mounted and
         * quietly retries mount after insertion. The poll never writes or
         * formats card contents. */
        (void)sdcardHotplugPoll();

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
