#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace Power
{
/*
 * PowerMonitor owns the board-level power policy:
 *   - charger status debouncing/classification;
 *   - filtered pack-voltage measurement, approximate state-of-charge (0-100%)
 *     estimation and charge-based low/critical thresholds;
 *   - time-persistent critical low-charge confirmation for auto-shutdown;
 *   - the on/off/sleep/wake state machine;
 *   - the single worker that schedules all of the above.
 *
 * All timestamps are monotonic steady-clock milliseconds. Battery voltages are
 * pack voltages in millivolts (not the divided ADC-pin voltage).
 */
enum class PowerState : uint8_t
{
    BOOT = 0,
    ACTIVE,
    SLEEP_PREPARING,
    SLEEPING,
    WAKE_PREPARING,
    SHUTDOWN_PREPARING,
    OFF,
};

enum class ChargeStatus : uint8_t
{
    UNKNOWN = 0,
    NOT_CHARGING,
    CHARGING,
};

/* The charger-status input has no assumed polarity. UNKNOWN keeps charge
 * classification invalid instead of inventing a charging/not-charging value. */
enum class ChargeActiveLevel : int8_t
{
    UNKNOWN = -1,
    ACTIVE_LOW = 0,
    ACTIVE_HIGH = 1,
};

enum class BatteryLevel : uint8_t
{
    UNKNOWN = 0,
    NORMAL,
    LOW,
    CRITICAL,
};

struct PowerConfig
{
    ChargeActiveLevel charge_status_active_level = ChargeActiveLevel::UNKNOWN;
    uint8_t charge_debounce_samples = 3;

    uint8_t voltage_filter_samples = 4;

    /* Estimated state-of-charge thresholds (percent). CRITICAL is only a
     * charge classification; automatic shutdown additionally requires that
     * classification to persist continuously for critical_low_persist_ms
     * while not charging. Recovery thresholds provide hysteresis. */
    uint8_t battery_critical_percent = 5;
    uint8_t battery_low_percent = 20;
    uint8_t battery_critical_recovery_percent = 10;
    uint8_t battery_low_recovery_percent = 25;

    /* Pack-voltage window that represents a connected single-cell Li-ion
     * battery. Readings outside it are treated as battery-absent/unknown and
     * can never make auto-shutdown eligible. */
    int battery_present_min_mv = 2500;
    int battery_present_max_mv = 4500;

    /* Continuous critical-low-charge time before auto-shutdown is allowed.
     * A brief sag or a fast voltage collapse is not a shutdown trigger. */
    uint32_t critical_low_persist_ms = 60000;

    uint32_t charge_sample_interval_ms = 250;
    uint32_t voltage_sample_interval_ms = 1000;
    uint32_t boot_timeout_ms = 2000;

    /* Light sleep is woken by the timer after this interval. Zero means no
     * timer wake source is installed (only reset/power-cycle can wake). */
    uint32_t light_sleep_wake_interval_ms = 60000;
};

struct PowerSnapshot
{
    PowerState state = PowerState::BOOT;
    ChargeStatus charge_status = ChargeStatus::UNKNOWN;
    BatteryLevel battery_level = BatteryLevel::UNKNOWN;

    /* Filtered pack voltage and latest raw pack voltage, both in mV. */
    int battery_mv = 0;
    int raw_battery_mv = 0;
    bool battery_valid = false;

    /* Approximate remaining charge, 0..100; -1 while unavailable. */
    int battery_percent = -1;
    /* Continuous critical-low-charge duration and whether it has persisted
     * long enough (while not charging) for auto-shutdown. */
    uint64_t critical_low_elapsed_ms = 0;
    bool auto_shutdown_eligible = false;

    /* charge_status_valid is true only after the configured polarity produced
     * a debounced classification. */
    bool charge_status_valid = false;

    uint64_t timestamp_ms = 0;
    uint64_t state_since_ms = 0;
    uint64_t state_transitions = 0;
};

class PowerMonitor
{
    public:
        using DataSubscriber = std::function<void(const PowerSnapshot&)>;
        using SubscriptionId = uint64_t;

        static constexpr SubscriptionId kInvalidSubscriptionId = 0;

        PowerMonitor();
        explicit PowerMonitor(const PowerConfig& config);
        ~PowerMonitor();

        PowerMonitor(const PowerMonitor &) = delete;
        PowerMonitor &operator=(const PowerMonitor &) = delete;
        PowerMonitor(PowerMonitor &&) = delete;
        PowerMonitor &operator=(PowerMonitor &&) = delete;

        static PowerMonitor& instance();

        SubscriptionId subscribe(DataSubscriber subscriber);
        bool unsubscribe(SubscriptionId subscription_id);
        std::optional<PowerSnapshot> getLatestStatus() const;
        bool isRunning() const;

        /* Requests are thread-safe and only enqueue an event; the worker owns
         * every state transition. requestWake() cannot interrupt a CPU that is
         * already in platform light sleep: the wake must first be produced by
         * a configured platform wake source (for example the sleep timer). */
        bool requestPowerOn();
        bool requestPowerOff();
        bool requestSleep();
        bool requestWake();

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
};
}  // namespace Power
