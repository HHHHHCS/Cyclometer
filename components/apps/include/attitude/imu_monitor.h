#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace Attitude
{
struct ImuData
{
    std::chrono::steady_clock::time_point timestamp;
    std::array<float, 3> acceleration_mps2;
    std::array<float, 3> angular_velocity_dps;
    float temperature_c;
    float pressure_pa;
    bool pressure_valid;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    bool yaw_valid;

    ImuData()
        : timestamp(std::chrono::steady_clock::now())
        , acceleration_mps2{0.0f, 0.0f, 0.0f}
        , angular_velocity_dps{0.0f, 0.0f, 0.0f}
        , temperature_c(0.0f)
        , pressure_pa(0.0f)
        , pressure_valid(false)
        , roll_deg(0.0f)
        , pitch_deg(0.0f)
        , yaw_deg(0.0f)
        , yaw_valid(false)
    {
    }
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
