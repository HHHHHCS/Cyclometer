#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace Attitude
{
enum class MagneticGateState : uint8_t
{
    BLOCKED = 0,
    UNSTABLE,
    READY,
};

struct ImuData
{
    std::chrono::steady_clock::time_point timestamp;
    std::array<float, 3> acceleration_mps2;
    std::array<float, 3> angular_velocity_dps;
    // Observability-only magnetic facts carried above the BSP raw-sample seam.
    // These fields are not public-heading eligible and must not redefine yaw/heading semantics.
    std::array<int16_t, 3> magnetic_raw;
    bool magnetic_reachable;
    bool magnetic_valid;
    bool magnetic_overflow;
    int8_t magnetic_status_code;
    MagneticGateState magnetic_gate_state;
    uint16_t magnetic_healthy_streak;
    std::array<float, 2> magnetic_calibration_bias;
    bool magnetic_calibration_ready;
    uint16_t magnetic_calibration_samples;
    float magnetic_candidate_deg;
    bool magnetic_candidate_valid;
    // Observability-only magnetic-to-true learning seam. These fields remain
    // source-local and must not feed public heading arbitration yet.
    bool magnetic_true_reference_valid;
    bool magnetic_true_reference_healthy;
    bool magnetic_true_reference_fresh;
    uint32_t magnetic_true_reference_age_ms;
    float magnetic_true_reference_speed_kph;
    bool magnetic_true_reference_bench;
    float magnetic_true_offset_deg;
    bool magnetic_true_offset_valid;
    uint16_t magnetic_true_offset_samples;
    float magnetic_true_offset_error_deg;
    float magnetic_true_candidate_deg;
    bool magnetic_true_candidate_valid;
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
        , magnetic_raw{0, 0, 0}
        , magnetic_reachable(false)
        , magnetic_valid(false)
        , magnetic_overflow(false)
        , magnetic_status_code(0)
        , magnetic_gate_state(MagneticGateState::BLOCKED)
        , magnetic_healthy_streak(0)
        , magnetic_calibration_bias{0.0f, 0.0f}
        , magnetic_calibration_ready(false)
        , magnetic_calibration_samples(0)
        , magnetic_candidate_deg(0.0f)
        , magnetic_candidate_valid(false)
        , magnetic_true_reference_valid(false)
        , magnetic_true_reference_healthy(false)
        , magnetic_true_reference_fresh(false)
        , magnetic_true_reference_age_ms(0)
        , magnetic_true_reference_speed_kph(0.0f)
        , magnetic_true_reference_bench(false)
        , magnetic_true_offset_deg(0.0f)
        , magnetic_true_offset_valid(false)
        , magnetic_true_offset_samples(0)
        , magnetic_true_offset_error_deg(0.0f)
        , magnetic_true_candidate_deg(0.0f)
        , magnetic_true_candidate_valid(false)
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
