#include <chrono>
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

struct HeadingHealthSnapshot
{
    bool has_imu = false;
    bool heading_valid = false;
    bool moving = false;
    bool magnetic_reachable = false;
    bool magnetic_valid = false;
    bool magnetic_overflow = false;
    int magnetic_status_code = 0;
    Attitude::MagneticGateState magnetic_gate_state = Attitude::MagneticGateState::BLOCKED;
    uint16_t magnetic_healthy_streak = 0;
    bool magnetic_calibration_ready = false;
    uint16_t magnetic_calibration_samples = 0;
    float magnetic_candidate_deg = 0.0f;
    bool magnetic_candidate_valid = false;
    bool magnetic_true_reference_valid = false;
    bool magnetic_true_reference_healthy = false;
    bool magnetic_true_reference_fresh = false;
    uint32_t magnetic_true_reference_age_ms = 0;
    float magnetic_true_reference_speed_kph = 0.0f;
    bool magnetic_true_reference_bench = false;
    bool magnetic_true_offset_valid = false;
    uint16_t magnetic_true_offset_samples = 0;
    float magnetic_true_offset_deg = 0.0f;
    float magnetic_true_offset_error_deg = 0.0f;
    float magnetic_true_candidate_deg = 0.0f;
    bool magnetic_true_candidate_valid = false;
    const char *source_state = "NONE";
};

struct IndoorCheckpointSnapshot
{
    int32_t imu_age_ms = -1;
    int32_t nav_age_ms = -1;
    int32_t ride_age_ms = -1;
    bool position_valid = false;
    int32_t position_age_ms = -1;
    bool moving = false;
    bool heading_valid = false;
    const char *fallback = "NORTH_UP";
};

template<typename Clock>
int32_t ageMsSince(const std::chrono::time_point<Clock> &timestamp,
                   const std::chrono::time_point<Clock> &now)
{
    const int64_t age_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now - timestamp).count();
    return static_cast<int32_t>(age_ms < 0 ? 0 : age_ms);
}

uint8_t ageBucketMs(const int32_t age_ms)
{
    if (age_ms < 0)
    {
        return 255;
    }

    if (age_ms <= 250)
    {
        return 0;
    }

    if (age_ms <= 1000)
    {
        return 1;
    }

    if (age_ms <= 3000)
    {
        return 2;
    }

    if (age_ms <= 10000)
    {
        return 3;
    }

    return 4;
}

const char *toMagneticGateStateString(const Attitude::MagneticGateState state)
{
    switch (state)
    {
        case Attitude::MagneticGateState::READY:
        {
            return "READY";
        }
        case Attitude::MagneticGateState::UNSTABLE:
        {
            return "UNSTABLE";
        }
        case Attitude::MagneticGateState::BLOCKED:
        default:
        {
            return "BLOCKED";
        }
    }
}

bool headingHealthSnapshotEquals(const HeadingHealthSnapshot &lhs,
                                 const HeadingHealthSnapshot &rhs)
{
    return lhs.has_imu == rhs.has_imu
        && lhs.heading_valid == rhs.heading_valid
        && lhs.moving == rhs.moving
        && lhs.magnetic_reachable == rhs.magnetic_reachable
        && lhs.magnetic_valid == rhs.magnetic_valid
        && lhs.magnetic_overflow == rhs.magnetic_overflow
        && lhs.magnetic_status_code == rhs.magnetic_status_code
        && lhs.magnetic_gate_state == rhs.magnetic_gate_state
        && lhs.magnetic_healthy_streak == rhs.magnetic_healthy_streak
        && lhs.magnetic_calibration_ready == rhs.magnetic_calibration_ready
        && lhs.magnetic_calibration_samples == rhs.magnetic_calibration_samples
        && lhs.magnetic_candidate_deg == rhs.magnetic_candidate_deg
        && lhs.magnetic_candidate_valid == rhs.magnetic_candidate_valid
        && lhs.magnetic_true_reference_valid == rhs.magnetic_true_reference_valid
        && lhs.magnetic_true_reference_healthy == rhs.magnetic_true_reference_healthy
        && lhs.magnetic_true_reference_fresh == rhs.magnetic_true_reference_fresh
        && lhs.magnetic_true_reference_age_ms == rhs.magnetic_true_reference_age_ms
        && lhs.magnetic_true_reference_speed_kph == rhs.magnetic_true_reference_speed_kph
        && lhs.magnetic_true_reference_bench == rhs.magnetic_true_reference_bench
        && lhs.magnetic_true_offset_valid == rhs.magnetic_true_offset_valid
        && lhs.magnetic_true_offset_samples == rhs.magnetic_true_offset_samples
        && lhs.magnetic_true_offset_deg == rhs.magnetic_true_offset_deg
        && lhs.magnetic_true_offset_error_deg == rhs.magnetic_true_offset_error_deg
        && lhs.magnetic_true_candidate_deg == rhs.magnetic_true_candidate_deg
        && lhs.magnetic_true_candidate_valid == rhs.magnetic_true_candidate_valid
        && lhs.source_state == rhs.source_state;
}

bool indoorCheckpointSnapshotEqualsForLogging(const IndoorCheckpointSnapshot &lhs,
                                              const IndoorCheckpointSnapshot &rhs)
{
    return ageBucketMs(lhs.imu_age_ms) == ageBucketMs(rhs.imu_age_ms)
        && ageBucketMs(lhs.nav_age_ms) == ageBucketMs(rhs.nav_age_ms)
        && ageBucketMs(lhs.ride_age_ms) == ageBucketMs(rhs.ride_age_ms)
        && lhs.position_valid == rhs.position_valid
        && ageBucketMs(lhs.position_age_ms) == ageBucketMs(rhs.position_age_ms)
        && lhs.moving == rhs.moving
        && lhs.heading_valid == rhs.heading_valid
        && lhs.fallback == rhs.fallback;
}

const char *resolveHeadingSourceState(const std::optional<Navigation::NavigationState> &navigation_state,
                                      const std::optional<Attitude::ImuData> &imu_data)
{
    if (imu_data.has_value()
        && (imu_data->magnetic_reachable
            || imu_data->magnetic_valid
            || imu_data->magnetic_overflow
            || imu_data->magnetic_status_code != 0))
    {
        return "MAG_OBS_ONLY";
    }

    if (navigation_state.has_value()
        && navigation_state->heading_valid
        && navigation_state->moving)
    {
        return "GNSS_TRUE_TRACK_DEGRADED";
    }

    return "NONE";
}

HeadingHealthSnapshot makeHeadingHealthSnapshot(
    const std::optional<Navigation::NavigationState> &navigation_state,
    const std::optional<Attitude::ImuData> &imu_data)
{
    HeadingHealthSnapshot snapshot;

    if (navigation_state.has_value())
    {
        snapshot.heading_valid = navigation_state->heading_valid;
        snapshot.moving = navigation_state->moving;
    }

    if (imu_data.has_value())
    {
        snapshot.has_imu = true;
        snapshot.magnetic_reachable = imu_data->magnetic_reachable;
        snapshot.magnetic_valid = imu_data->magnetic_valid;
        snapshot.magnetic_overflow = imu_data->magnetic_overflow;
        snapshot.magnetic_status_code = imu_data->magnetic_status_code;
        snapshot.magnetic_gate_state = imu_data->magnetic_gate_state;
        snapshot.magnetic_healthy_streak = imu_data->magnetic_healthy_streak;
        snapshot.magnetic_calibration_ready = imu_data->magnetic_calibration_ready;
        snapshot.magnetic_calibration_samples = imu_data->magnetic_calibration_samples;
        snapshot.magnetic_candidate_deg = imu_data->magnetic_candidate_deg;
        snapshot.magnetic_candidate_valid = imu_data->magnetic_candidate_valid;
        snapshot.magnetic_true_reference_valid = imu_data->magnetic_true_reference_valid;
        snapshot.magnetic_true_reference_healthy = imu_data->magnetic_true_reference_healthy;
        snapshot.magnetic_true_reference_fresh = imu_data->magnetic_true_reference_fresh;
        snapshot.magnetic_true_reference_age_ms = imu_data->magnetic_true_reference_age_ms;
        snapshot.magnetic_true_reference_speed_kph = imu_data->magnetic_true_reference_speed_kph;
        snapshot.magnetic_true_reference_bench = imu_data->magnetic_true_reference_bench;
        snapshot.magnetic_true_offset_valid = imu_data->magnetic_true_offset_valid;
        snapshot.magnetic_true_offset_samples = imu_data->magnetic_true_offset_samples;
        snapshot.magnetic_true_offset_deg = imu_data->magnetic_true_offset_deg;
        snapshot.magnetic_true_offset_error_deg = imu_data->magnetic_true_offset_error_deg;
        snapshot.magnetic_true_candidate_deg = imu_data->magnetic_true_candidate_deg;
        snapshot.magnetic_true_candidate_valid = imu_data->magnetic_true_candidate_valid;
    }

    snapshot.source_state = resolveHeadingSourceState(navigation_state, imu_data);
    return snapshot;
}

IndoorCheckpointSnapshot makeIndoorCheckpointSnapshot(
    const std::optional<Navigation::NavigationState> &navigation_state,
    const std::optional<Attitude::ImuData> &imu_data,
    const std::optional<Ride::RideMetrics> &ride_metrics)
{
    IndoorCheckpointSnapshot snapshot;
    const auto steady_now = std::chrono::steady_clock::now();
    const auto system_now = std::chrono::system_clock::now();

    if (imu_data.has_value())
    {
        snapshot.imu_age_ms = ageMsSince(imu_data->timestamp, steady_now);
    }

    if (navigation_state.has_value())
    {
        snapshot.nav_age_ms = ageMsSince(navigation_state->timestamp, steady_now);
        snapshot.position_valid = navigation_state->position_valid;
        if (navigation_state->position_valid)
        {
            snapshot.position_age_ms = ageMsSince(navigation_state->position_timestamp, system_now);
        }
        snapshot.moving = navigation_state->moving;
        snapshot.heading_valid = navigation_state->heading_valid;
    }

    if (ride_metrics.has_value())
    {
        snapshot.ride_age_ms = ageMsSince(ride_metrics->timestamp, steady_now);
    }

    snapshot.fallback = snapshot.heading_valid ? "PUBLIC_HEADING" : "NORTH_UP";
    return snapshot;
}

void logHeadingHealth(const HeadingHealthSnapshot &snapshot)
{
    PLATFORM_LOGI(kMainLogTag,
                  "hdghealth state=%s heading_valid=%d moving=%d mag_reachable=%d mag_valid=%d mag_overflow=%d mag_code=%d mag_gate=%s mag_streak=%u mag_cal_ready=%d mag_cal_samples=%u mag_cand_valid=%d mag_cand_deg=%.1f mag_true_ref_valid=%d mag_true_ref_healthy=%d mag_true_ref_fresh=%d mag_true_ref_age_ms=%u mag_true_ref_speed=%.1f mag_true_ref_bench=%d mag_true_offset_valid=%d mag_true_offset_samples=%u mag_true_offset_deg=%.1f mag_true_offset_err=%.1f mag_true_cand_valid=%d mag_true_cand_deg=%.1f",
                  snapshot.source_state,
                  snapshot.heading_valid,
                  snapshot.moving,
                  snapshot.magnetic_reachable,
                  snapshot.magnetic_valid,
                  snapshot.magnetic_overflow,
                  snapshot.magnetic_status_code,
                  toMagneticGateStateString(snapshot.magnetic_gate_state),
                  snapshot.magnetic_healthy_streak,
                  snapshot.magnetic_calibration_ready,
                  snapshot.magnetic_calibration_samples,
                  snapshot.magnetic_candidate_valid,
                  snapshot.magnetic_candidate_deg,
                  snapshot.magnetic_true_reference_valid,
                  snapshot.magnetic_true_reference_healthy,
                  snapshot.magnetic_true_reference_fresh,
                  snapshot.magnetic_true_reference_age_ms,
                  snapshot.magnetic_true_reference_speed_kph,
                  snapshot.magnetic_true_reference_bench,
                  snapshot.magnetic_true_offset_valid,
                  snapshot.magnetic_true_offset_samples,
                  snapshot.magnetic_true_offset_deg,
                  snapshot.magnetic_true_offset_error_deg,
                  snapshot.magnetic_true_candidate_valid,
                  snapshot.magnetic_true_candidate_deg);
}

void logIndoorCheckpoint(const IndoorCheckpointSnapshot &snapshot)
{
    PLATFORM_LOGI(kMainLogTag,
                  "indoorckpt imu_age_ms=%d nav_age_ms=%d ride_age_ms=%d pos_valid=%d pos_age_ms=%d moving=%d heading_valid=%d fallback=%s",
                  snapshot.imu_age_ms,
                  snapshot.nav_age_ms,
                  snapshot.ride_age_ms,
                  snapshot.position_valid,
                  snapshot.position_age_ms,
                  snapshot.moving,
                  snapshot.heading_valid,
                  snapshot.fallback);
}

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
    bool have_last_heading_health = false;
    HeadingHealthSnapshot last_heading_health;
    int64_t last_heading_health_log_us = 0;
    bool have_last_indoor_checkpoint = false;
    IndoorCheckpointSnapshot last_indoor_checkpoint;
    int64_t last_indoor_checkpoint_log_us = 0;

    while (true)
    {
        const std::optional<Attitude::ImuData> imu_data =
            Attitude::ImuMonitor::instance().getLatestData();
        const std::optional<Navigation::NavigationState> navigation_state =
            Navigation::NavigationStateService::instance().getLatestState();
        const std::optional<Ride::RideMetrics> ride_metrics =
            Ride::OdoTripService::instance().getLatestMetrics();
        const IndoorCheckpointSnapshot indoor_checkpoint =
            makeIndoorCheckpointSnapshot(navigation_state, imu_data, ride_metrics);
        const int64_t now_us = platformTimeNowUs();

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

        if (!have_last_indoor_checkpoint
            || !indoorCheckpointSnapshotEqualsForLogging(last_indoor_checkpoint, indoor_checkpoint)
            || (now_us - last_indoor_checkpoint_log_us) >= 5000000)
        {
            logIndoorCheckpoint(indoor_checkpoint);
            last_indoor_checkpoint = indoor_checkpoint;
            have_last_indoor_checkpoint = true;
            last_indoor_checkpoint_log_us = now_us;
        }

        if (imu_data.has_value())
        {
            const HeadingHealthSnapshot heading_health =
                makeHeadingHealthSnapshot(navigation_state, imu_data);
            if (!have_last_heading_health
                || !headingHealthSnapshotEquals(last_heading_health, heading_health)
                || (now_us - last_heading_health_log_us) >= 5000000)
            {
                logHeadingHealth(heading_health);
                last_heading_health = heading_health;
                have_last_heading_health = true;
                last_heading_health_log_us = now_us;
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
