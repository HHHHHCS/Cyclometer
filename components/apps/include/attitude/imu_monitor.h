#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace Attitude
{
/*
 * Sensor snapshot plus the attitude produced by Attitude::Ekf::AttitudeEkf.
 * Roll/pitch/yaw are ZYX angles in degrees from the EKF (body FLU -> world
 * NWU). yaw is counter-clockwise from magnetic north; heading is clockwise
 * from magnetic north. Without a valid MAG reference only roll/pitch are
 * absolute and yaw is gyro-relative.
 */
struct ImuData
{
    std::chrono::steady_clock::time_point timestamp{};

    std::array<float, 3> acceleration_mps2{0.0f, 0.0f, 0.0f};
    std::array<float, 3> angular_velocity_dps{0.0f, 0.0f, 0.0f};
    std::array<int16_t, 3> magnetic_raw{0, 0, 0};
    std::array<float, 3> magnetic_ut{0.0f, 0.0f, 0.0f};

    bool magnetometer_ready = false;
    bool magnetic_valid = false;
    bool mag_used = false;

    float temperature_c = 0.0f;
    float pressure_pa = 0.0f;
    bool pressure_valid = false;

    bool attitude_valid = false;
    bool heading_referenced = false;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float yaw_deg = 0.0f;
    float heading_deg = 0.0f;
    std::array<float, 3> attitude_std_deg{0.0f, 0.0f, 0.0f};
};

class ImuMonitor
{
    public:
        using DataSubscriber = std::function<void(const ImuData&)>;
        using SubscriptionId = uint64_t;

        static constexpr SubscriptionId kInvalidSubscriptionId = 0;

        ImuMonitor();
        ~ImuMonitor();

        ImuMonitor(const ImuMonitor &) = delete;
        ImuMonitor &operator=(const ImuMonitor &) = delete;
        ImuMonitor(ImuMonitor &&) = delete;
        ImuMonitor &operator=(ImuMonitor &&) = delete;

        static ImuMonitor& instance();

        SubscriptionId subscribe(DataSubscriber subscriber);
        bool unsubscribe(SubscriptionId subscription_id);
        std::optional<ImuData> getLatestData() const;
        bool isRunning() const;

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
};
}  // namespace Attitude
