#include "power_monitor/power_monitor.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

#include "esp_err.h"
#include "esp_sleep.h"

#include "charger_manager.hpp"
#include "fsm.hpp"
#include "state.hpp"

#include "power.h"

#include "data_publisher/data_publisher.hpp"
#include "platform_abstraction/platform_log.h"

namespace
{
constexpr char kPowerLogTag[] = "power_monitor";
constexpr uint8_t kMaxVoltageWindowSamples = 32;
constexpr uint8_t kMaxDebounceSamples = 20;
constexpr uint8_t kMaxCriticalConfirmSamples = 20;
constexpr uint32_t kMinSampleIntervalMs = 10;
constexpr uint32_t kSchedulerTickMs = 100;
constexpr size_t kMaxPendingEvents = 16;

uint64_t steadyNowMs()
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

Power::PowerConfig normalizeConfig(Power::PowerConfig config)
{
    const Power::PowerConfig defaults;

    if (config.charge_status_active_level != Power::ChargeActiveLevel::ACTIVE_LOW
        && config.charge_status_active_level != Power::ChargeActiveLevel::ACTIVE_HIGH)
    {
        config.charge_status_active_level = Power::ChargeActiveLevel::UNKNOWN;
    }

    config.charge_debounce_samples =
        std::max<uint8_t>(1, std::min<uint8_t>(config.charge_debounce_samples, kMaxDebounceSamples));
    config.voltage_filter_samples =
        std::max<uint8_t>(1, std::min<uint8_t>(config.voltage_filter_samples, kMaxVoltageWindowSamples));
    config.critical_confirm_samples = std::max<uint8_t>(
        1, std::min<uint8_t>(config.critical_confirm_samples, kMaxCriticalConfirmSamples));

    const bool thresholds_valid =
        config.battery_critical_mv > 0
        && config.battery_low_mv > config.battery_critical_mv
        && config.battery_critical_recovery_mv > config.battery_critical_mv
        && config.battery_low_recovery_mv > config.battery_low_mv
        && config.battery_critical_recovery_mv <= config.battery_low_recovery_mv;
    if (!thresholds_valid)
    {
        PLATFORM_LOGW(kPowerLogTag,
                      "Invalid battery thresholds; falling back to defaults "
                      "(critical=%d low=%d critical_recovery=%d low_recovery=%d mV).",
                      defaults.battery_critical_mv,
                      defaults.battery_low_mv,
                      defaults.battery_critical_recovery_mv,
                      defaults.battery_low_recovery_mv);
        config.battery_critical_mv = defaults.battery_critical_mv;
        config.battery_low_mv = defaults.battery_low_mv;
        config.battery_critical_recovery_mv = defaults.battery_critical_recovery_mv;
        config.battery_low_recovery_mv = defaults.battery_low_recovery_mv;
    }

    config.charge_sample_interval_ms = std::max(config.charge_sample_interval_ms, kMinSampleIntervalMs);
    config.voltage_sample_interval_ms = std::max(config.voltage_sample_interval_ms, kMinSampleIntervalMs);
    return config;
}

Power::PowerConfig defaultPowerConfig()
{
    Power::PowerConfig config;
    /* The charge-status active level is still unverified on the current board.
     * Set ACTIVE_LOW or ACTIVE_HIGH here once measured. */
    config.charge_status_active_level = Power::ChargeActiveLevel::UNKNOWN;
    return config;
}

struct VoltageSnapshot
{
    bool valid = false;
    int raw_mv = 0;
    int battery_mv = 0;
    Power::BatteryLevel level = Power::BatteryLevel::UNKNOWN;
};

/*
 * Sliding-window voltage filter plus hysteresis. Critical is confirmed only
 * after consecutive filtered samples at/below the critical threshold; this
 * prevents a single noisy ADC sample from turning the device off. An invalid
 * sample clears the filter and makes the published level UNKNOWN without
 * erasing the last confirmed level used for recovery hysteresis.
 */
class VoltageMonitor final
{
    public:
        explicit VoltageMonitor(const Power::PowerConfig& config)
            : config_(config)
        {
            window_.fill(0);
        }

        VoltageSnapshot update(const bool read_ok, const int battery_mv, const uint64_t /*now_ms*/)
        {
            if (!read_ok || battery_mv <= 0)
            {
                clearWindow();
                critical_samples_ = 0;
                snapshot_ = VoltageSnapshot();
                return snapshot_;
            }

            pushSample(battery_mv);
            const int filtered_mv = static_cast<int>(window_sum_ / window_count_);
            snapshot_.valid = true;
            snapshot_.raw_mv = battery_mv;
            snapshot_.battery_mv = filtered_mv;

            evaluate(filtered_mv);
            snapshot_.level = confirmed_level_;
            return snapshot_;
        }

        const VoltageSnapshot& snapshot() const
        {
            return snapshot_;
        }

    private:
        void clearWindow()
        {
            window_.fill(0);
            window_count_ = 0;
            window_head_ = 0;
            window_sum_ = 0;
        }

        void pushSample(const int battery_mv)
        {
            const uint8_t window_size = config_.voltage_filter_samples;
            if (window_count_ < window_size)
            {
                const uint8_t index =
                    static_cast<uint8_t>((window_head_ + window_count_) % window_size);
                window_[index] = battery_mv;
                window_count_++;
            }
            else
            {
                window_sum_ -= window_[window_head_];
                window_[window_head_] = battery_mv;
                window_head_ = static_cast<uint8_t>((window_head_ + 1) % window_size);
            }
            window_sum_ += battery_mv;
        }

        void evaluate(const int filtered_mv)
        {
            const int critical_mv = config_.battery_critical_mv;
            const int low_mv = config_.battery_low_mv;
            const int critical_recovery_mv = config_.battery_critical_recovery_mv;
            const int low_recovery_mv = config_.battery_low_recovery_mv;

            if (confirmed_level_ == Power::BatteryLevel::UNKNOWN)
            {
                if (filtered_mv <= critical_mv)
                {
                    if (++critical_samples_ >= config_.critical_confirm_samples)
                    {
                        confirmed_level_ = Power::BatteryLevel::CRITICAL;
                        critical_samples_ = 0;
                    }
                }
                else if (filtered_mv <= low_mv)
                {
                    confirmed_level_ = Power::BatteryLevel::LOW;
                    critical_samples_ = 0;
                }
                else
                {
                    confirmed_level_ = Power::BatteryLevel::NORMAL;
                    critical_samples_ = 0;
                }
                return;
            }

            if (confirmed_level_ == Power::BatteryLevel::CRITICAL)
            {
                if (filtered_mv >= critical_recovery_mv)
                {
                    confirmed_level_ = filtered_mv >= low_recovery_mv
                        ? Power::BatteryLevel::NORMAL
                        : Power::BatteryLevel::LOW;
                    critical_samples_ = 0;
                }
                return;
            }

            if (filtered_mv <= critical_mv)
            {
                if (++critical_samples_ >= config_.critical_confirm_samples)
                {
                    confirmed_level_ = Power::BatteryLevel::CRITICAL;
                    critical_samples_ = 0;
                }
                return;
            }

            critical_samples_ = 0;
            if (confirmed_level_ == Power::BatteryLevel::NORMAL)
            {
                if (filtered_mv <= low_mv)
                {
                    confirmed_level_ = Power::BatteryLevel::LOW;
                }
            }
            else if (confirmed_level_ == Power::BatteryLevel::LOW)
            {
                if (filtered_mv >= low_recovery_mv)
                {
                    confirmed_level_ = Power::BatteryLevel::NORMAL;
                }
            }
        }

        Power::PowerConfig config_;
        std::array<int, kMaxVoltageWindowSamples> window_{};
        uint8_t window_count_ = 0;
        uint8_t window_head_ = 0;
        int64_t window_sum_ = 0;
        Power::BatteryLevel confirmed_level_ = Power::BatteryLevel::UNKNOWN;
        uint8_t critical_samples_ = 0;
        VoltageSnapshot snapshot_;
};

const char* chargeStatusName(const Power::ChargeStatus status)
{
    switch (status)
    {
        case Power::ChargeStatus::CHARGING:
            return "CHARGING";
        case Power::ChargeStatus::NOT_CHARGING:
            return "NOT_CHARGING";
        case Power::ChargeStatus::UNKNOWN:
        default:
            return "UNKNOWN";
    }
}

const char* batteryLevelName(const Power::BatteryLevel level)
{
    switch (level)
    {
        case Power::BatteryLevel::NORMAL:
            return "NORMAL";
        case Power::BatteryLevel::LOW:
            return "LOW";
        case Power::BatteryLevel::CRITICAL:
            return "CRITICAL";
        case Power::BatteryLevel::UNKNOWN:
        default:
            return "UNKNOWN";
    }
}
}  // namespace

namespace Power
{
class PowerMonitor::Impl final : public StateContext
{
    public:
        explicit Impl(const PowerConfig& requested_config)
            : config_(normalizeConfig(requested_config))
            , charger_(ChargerConfig{config_.charge_status_active_level,
                                     config_.charge_debounce_samples})
            , voltage_(config_)
            , fsm_(*this)
            , publisher_(std::make_unique<Publisher<PowerSnapshot>>())
            , running_(false)
            , worker_()
            , event_mutex_()
            , event_cv_()
            , events_()
            , stop_requested_(false)
            , status_mutex_()
            , latest_status_()
            , state_since_ms_(steadyNowMs())
            , next_charge_ms_(state_since_ms_)
            , next_voltage_ms_(state_since_ms_)
            , boot_deadline_ms_(state_since_ms_ + config_.boot_timeout_ms)
            , voltage_attempted_(false)
            , sleep_action_pending_(false)
            , shutdown_action_pending_(false)
            , charge_read_error_logged_(false)
            , voltage_read_error_logged_(false)
        {
            fsm_.start();

            if (config_.charge_status_active_level == ChargeActiveLevel::UNKNOWN)
            {
                PLATFORM_LOGW(kPowerLogTag,
                              "Charge-status active level is UNKNOWN; charging indication stays unavailable until it is configured.");
            }

            PLATFORM_LOGI(kPowerLogTag,
                          "Power monitor starting: charge=%u ms voltage=%u ms boot_timeout=%u ms light_sleep_wake=%u ms.",
                          static_cast<unsigned int>(config_.charge_sample_interval_ms),
                          static_cast<unsigned int>(config_.voltage_sample_interval_ms),
                          static_cast<unsigned int>(config_.boot_timeout_ms),
                          static_cast<unsigned int>(config_.light_sleep_wake_interval_ms));

            running_.store(true, std::memory_order_release);
            worker_ = std::thread(&Impl::workerLoop, this);
        }

        ~Impl() override
        {
            stop();
        }

        SubscriptionId subscribe(DataSubscriber subscriber)
        {
            if (!publisher_)
            {
                return PowerMonitor::kInvalidSubscriptionId;
            }
            return publisher_->subscribe(std::move(subscriber));
        }

        bool unsubscribe(const SubscriptionId subscription_id)
        {
            if (!publisher_)
            {
                return false;
            }
            return publisher_->unsubscribe(subscription_id);
        }

        std::optional<PowerSnapshot> getLatestStatus() const
        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            return latest_status_;
        }

        bool isRunning() const
        {
            return running_.load(std::memory_order_acquire);
        }

        bool requestEvent(const PowerEvent event)
        {
            return enqueueEvent(event, false);
        }

    private:
        bool isCharging() const override
        {
            const ChargerSnapshot& snapshot = charger_.snapshot();
            return snapshot.valid && snapshot.status == ChargeStatus::CHARGING;
        }

        bool isCriticalBattery() const override
        {
            const VoltageSnapshot& snapshot = voltage_.snapshot();
            return snapshot.valid && snapshot.level == BatteryLevel::CRITICAL;
        }

        void requestTransition(const PowerState target) override
        {
            fsm_.requestTransition(target);
        }

        bool enqueueEvent(const PowerEvent event, const bool internal)
        {
            bool accepted = false;
            {
                std::lock_guard<std::mutex> lock(event_mutex_);
                if (!stop_requested_ && (internal || events_.size() < kMaxPendingEvents))
                {
                    events_.push_back(event);
                    accepted = true;
                }
            }
            if (accepted)
            {
                event_cv_.notify_one();
            }
            return accepted;
        }

        bool isStopRequested()
        {
            std::lock_guard<std::mutex> lock(event_mutex_);
            return stop_requested_;
        }

        void stop()
        {
            {
                std::lock_guard<std::mutex> lock(event_mutex_);
                stop_requested_ = true;
            }
            event_cv_.notify_all();
            if (worker_.joinable())
            {
                worker_.join();
            }
            running_.store(false, std::memory_order_release);
        }

        PowerSnapshot buildSnapshot(const uint64_t now_ms) const
        {
            const ChargerSnapshot& charger = charger_.snapshot();
            const VoltageSnapshot& voltage = voltage_.snapshot();

            PowerSnapshot snapshot;
            snapshot.state = fsm_.currentState();
            snapshot.charge_status = charger.valid ? charger.status : ChargeStatus::UNKNOWN;
            snapshot.charge_status_valid = charger.valid;
            snapshot.battery_level = voltage.valid ? voltage.level : BatteryLevel::UNKNOWN;
            snapshot.battery_mv = voltage.battery_mv;
            snapshot.raw_battery_mv = voltage.raw_mv;
            snapshot.battery_valid = voltage.valid;
            snapshot.timestamp_ms = now_ms;
            snapshot.state_since_ms = state_since_ms_;
            snapshot.state_transitions = fsm_.transitionCount();
            return snapshot;
        }

        void publishSnapshot(const uint64_t now_ms)
        {
            const PowerSnapshot snapshot = buildSnapshot(now_ms);
            {
                std::lock_guard<std::mutex> lock(status_mutex_);
                latest_status_ = snapshot;
            }
            publisher_->publish(snapshot);
        }

        void workerLoop()
        {
            const uint64_t initial_now = steadyNowMs();
            next_charge_ms_ = initial_now;
            next_voltage_ms_ = initial_now;
            boot_deadline_ms_ = initial_now + config_.boot_timeout_ms;
            publishSnapshot(initial_now);

            while (!isStopRequested())
            {
                std::vector<PowerEvent> pending_events;
                {
                    std::lock_guard<std::mutex> lock(event_mutex_);
                    pending_events.assign(events_.begin(), events_.end());
                    events_.clear();
                }

                for (const PowerEvent event : pending_events)
                {
                    if (isStopRequested())
                    {
                        break;
                    }
                    dispatch(event);
                }
                if (isStopRequested())
                {
                    break;
                }

                performPendingHardwareActions();
                if (isStopRequested())
                {
                    break;
                }

                uint64_t now_ms = steadyNowMs();
                PowerState state = fsm_.currentState();
                if (state == PowerState::BOOT || state == PowerState::ACTIVE)
                {
                    if (now_ms >= next_charge_ms_)
                    {
                        sampleCharger(now_ms);
                        next_charge_ms_ = now_ms + config_.charge_sample_interval_ms;
                    }
                    if (now_ms >= next_voltage_ms_)
                    {
                        sampleVoltage(now_ms);
                        next_voltage_ms_ = now_ms + config_.voltage_sample_interval_ms;
                    }

                    now_ms = steadyNowMs();
                    state = fsm_.currentState();
                    if (state == PowerState::BOOT
                        && (voltage_attempted_ || now_ms >= boot_deadline_ms_))
                    {
                        dispatch(PowerEvent::BOOT_READY);
                    }
                    else if (state == PowerState::ACTIVE
                             && isCriticalBattery()
                             && !isCharging())
                    {
                        dispatch(PowerEvent::CRITICAL_BATTERY);
                    }
                }

                if (isStopRequested())
                {
                    break;
                }

                const uint64_t wait_ms = computeWaitMs(steadyNowMs());
                std::unique_lock<std::mutex> lock(event_mutex_);
                event_cv_.wait_for(lock,
                                   std::chrono::milliseconds(wait_ms),
                                   [this] { return stop_requested_ || !events_.empty(); });
            }

            running_.store(false, std::memory_order_release);
        }

        uint64_t computeWaitMs(const uint64_t now_ms) const
        {
            uint64_t wait_ms = kSchedulerTickMs;
            const PowerState state = fsm_.currentState();
            if (state == PowerState::BOOT || state == PowerState::ACTIVE)
            {
                uint64_t due_ms = std::min(next_charge_ms_, next_voltage_ms_);
                if (state == PowerState::BOOT)
                {
                    due_ms = std::min(due_ms, boot_deadline_ms_);
                }
                if (due_ms <= now_ms)
                {
                    return 0;
                }
                wait_ms = std::min(wait_ms, due_ms - now_ms);
            }
            return wait_ms;
        }

        void dispatch(const PowerEvent event)
        {
            if (!fsm_.dispatch(event))
            {
                return;
            }

            const Transition& transition = fsm_.lastTransition();
            handleTransition(transition.from, transition.to, steadyNowMs());
        }

        void handleTransition(const PowerState from, const PowerState to, const uint64_t now_ms)
        {
            state_since_ms_ = now_ms;
            PLATFORM_LOGI(kPowerLogTag,
                          "Power state %s -> %s.",
                          stateFor(from).name(),
                          stateFor(to).name());
            publishSnapshot(now_ms);

            if (from == PowerState::SLEEPING && to != PowerState::SLEEPING)
            {
                sleep_action_pending_ = false;
            }
            if (from == PowerState::SHUTDOWN_PREPARING && to != PowerState::SHUTDOWN_PREPARING)
            {
                shutdown_action_pending_ = false;
            }

            switch (to)
            {
                case PowerState::SLEEP_PREPARING:
                {
                    (void)enqueueEvent(PowerEvent::SLEEP_READY, true);
                    break;
                }
                case PowerState::SLEEPING:
                {
                    /* Run after the current event batch is drained, so a wake
                     * or power-off request already queued behind SLEEP_READY
                     * can still cancel the blocking sleep call. */
                    sleep_action_pending_ = true;
                    break;
                }
                case PowerState::WAKE_PREPARING:
                {
                    (void)enqueueEvent(PowerEvent::WAKE_READY, true);
                    break;
                }
                case PowerState::SHUTDOWN_PREPARING:
                {
                    /* Likewise, a queued POWER_ON_REQUEST can still cancel a
                     * shutdown that has not yet reached the hardware action. */
                    shutdown_action_pending_ = true;
                    break;
                }
                case PowerState::ACTIVE:
                {
                    if (from == PowerState::BOOT)
                    {
                        next_charge_ms_ = now_ms + config_.charge_sample_interval_ms;
                        next_voltage_ms_ = now_ms + config_.voltage_sample_interval_ms;
                    }
                    else
                    {
                        next_charge_ms_ = now_ms;
                        next_voltage_ms_ = now_ms;
                    }
                    break;
                }
                case PowerState::BOOT:
                {
                    voltage_attempted_ = false;
                    boot_deadline_ms_ = now_ms + config_.boot_timeout_ms;
                    next_charge_ms_ = now_ms;
                    next_voltage_ms_ = now_ms;
                    break;
                }
                case PowerState::OFF:
                default:
                {
                    break;
                }
            }
        }

        void performPendingHardwareActions()
        {
            if (shutdown_action_pending_
                && fsm_.currentState() == PowerState::SHUTDOWN_PREPARING)
            {
                shutdown_action_pending_ = false;
                enterShutdown();
                return;
            }

            if (sleep_action_pending_ && fsm_.currentState() == PowerState::SLEEPING)
            {
                sleep_action_pending_ = false;
                enterLightSleep();
            }
        }

        void enterLightSleep()
        {
            (void)esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
            if (config_.light_sleep_wake_interval_ms > 0)
            {
                const uint64_t wake_delay_us =
                    static_cast<uint64_t>(config_.light_sleep_wake_interval_ms) * 1000ULL;
                const esp_err_t wake_err = esp_sleep_enable_timer_wakeup(wake_delay_us);
                if (wake_err != ESP_OK)
                {
                    PLATFORM_LOGE(kPowerLogTag,
                                  "Failed to configure light-sleep timer wake, err=0x%x.",
                                  static_cast<unsigned int>(wake_err));
                    (void)enqueueEvent(PowerEvent::SLEEP_FAILED, true);
                    return;
                }
            }

            PLATFORM_LOGI(kPowerLogTag,
                          "Entering light sleep (timer wake=%u ms).",
                          static_cast<unsigned int>(config_.light_sleep_wake_interval_ms));
            const esp_err_t sleep_err = esp_light_sleep_start();
            if (sleep_err != ESP_OK)
            {
                PLATFORM_LOGE(kPowerLogTag,
                              "Light sleep failed, err=0x%x; returning to active.",
                              static_cast<unsigned int>(sleep_err));
                (void)enqueueEvent(PowerEvent::SLEEP_FAILED, true);
                return;
            }

            PLATFORM_LOGI(kPowerLogTag, "Woke from light sleep.");
            (void)enqueueEvent(PowerEvent::WAKE_REQUEST, true);
        }

        void enterShutdown()
        {
            PLATFORM_LOGI(kPowerLogTag,
                          "Entering deep sleep for power off; next wake/reset boots into BOOT.");
            (void)esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
            esp_deep_sleep_start();

            PLATFORM_LOGE(kPowerLogTag, "Deep sleep returned unexpectedly.");
            (void)enqueueEvent(PowerEvent::SHUTDOWN_FAILED, true);
        }

        void sampleCharger(const uint64_t now_ms)
        {
            int raw_level = 0;
            const int ret = powerReadChargeStatus(&raw_level);
            const bool read_ok =
                ret == POWER_OK && (raw_level == 0 || raw_level == 1);

            if (!read_ok)
            {
                if (!charge_read_error_logged_)
                {
                    PLATFORM_LOGW(kPowerLogTag,
                                  "Charge-status read failed (ret=%d); keeping last confirmed status.",
                                  ret);
                    charge_read_error_logged_ = true;
                }
            }
            else if (charge_read_error_logged_)
            {
                PLATFORM_LOGI(kPowerLogTag, "Charge-status read recovered.");
                charge_read_error_logged_ = false;
            }

            const ChargerSnapshot before = charger_.snapshot();
            const ChargerSnapshot after = charger_.update(read_ok, raw_level, now_ms);
            if (after.valid != before.valid || after.status != before.status)
            {
                if (after.valid)
                {
                    PLATFORM_LOGI(kPowerLogTag,
                                  "Charge status -> %s (raw=%d, transitions=%llu).",
                                  chargeStatusName(after.status),
                                  after.raw_level,
                                  static_cast<unsigned long long>(after.transitions));
                }
                else
                {
                    PLATFORM_LOGW(kPowerLogTag,
                                  "Charge status is unavailable (configured polarity is UNKNOWN or debounce is incomplete).");
                }
            }
            publishSnapshot(now_ms);
        }

        void sampleVoltage(const uint64_t now_ms)
        {
            BatteryReading reading = {};
            const int ret = powerReadBattery(&reading);
            const bool read_ok =
                ret == POWER_OK && reading.battery_valid != 0 && reading.battery_mv > 0;
            voltage_attempted_ = true;

            if (!read_ok)
            {
                if (!voltage_read_error_logged_)
                {
                    PLATFORM_LOGW(kPowerLogTag,
                                  "Battery voltage read unavailable (ret=%d valid=%u); battery state is UNKNOWN.",
                                  ret,
                                  static_cast<unsigned int>(reading.battery_valid));
                    voltage_read_error_logged_ = true;
                }
            }
            else if (voltage_read_error_logged_)
            {
                PLATFORM_LOGI(kPowerLogTag, "Battery voltage read recovered.");
                voltage_read_error_logged_ = false;
            }

            const VoltageSnapshot before = voltage_.snapshot();
            const VoltageSnapshot after = voltage_.update(read_ok, reading.battery_mv, now_ms);
            if (after.valid != before.valid || after.level != before.level)
            {
                if (after.valid)
                {
                    PLATFORM_LOGI(kPowerLogTag,
                                  "Battery level -> %s (filtered=%d mV, raw=%d mV).",
                                  batteryLevelName(after.level),
                                  after.battery_mv,
                                  after.raw_mv);
                }
                else
                {
                    PLATFORM_LOGW(kPowerLogTag, "Battery level -> UNKNOWN (voltage unavailable).");
                }
            }
            publishSnapshot(now_ms);
        }

        PowerConfig config_;
        ChargerManager charger_;
        VoltageMonitor voltage_;
        Fsm fsm_;
        std::unique_ptr<Publisher<PowerSnapshot>> publisher_;
        std::atomic<bool> running_;
        std::thread worker_;

        mutable std::mutex event_mutex_;
        std::condition_variable event_cv_;
        std::deque<PowerEvent> events_;
        bool stop_requested_;

        mutable std::mutex status_mutex_;
        std::optional<PowerSnapshot> latest_status_;

        uint64_t state_since_ms_;
        uint64_t next_charge_ms_;
        uint64_t next_voltage_ms_;
        uint64_t boot_deadline_ms_;
        bool voltage_attempted_;
        bool sleep_action_pending_;
        bool shutdown_action_pending_;
        bool charge_read_error_logged_;
        bool voltage_read_error_logged_;
};

PowerMonitor::PowerMonitor()
    : impl_(std::make_unique<Impl>(defaultPowerConfig()))
{
}

PowerMonitor::PowerMonitor(const PowerConfig& config)
    : impl_(std::make_unique<Impl>(config))
{
}

PowerMonitor::~PowerMonitor() = default;

PowerMonitor& PowerMonitor::instance()
{
    static PowerMonitor instance;
    return instance;
}

PowerMonitor::SubscriptionId PowerMonitor::subscribe(DataSubscriber subscriber)
{
    return impl_->subscribe(std::move(subscriber));
}

bool PowerMonitor::unsubscribe(const SubscriptionId subscription_id)
{
    return impl_->unsubscribe(subscription_id);
}

std::optional<PowerSnapshot> PowerMonitor::getLatestStatus() const
{
    return impl_->getLatestStatus();
}

bool PowerMonitor::isRunning() const
{
    return impl_->isRunning();
}

bool PowerMonitor::requestPowerOn()
{
    return impl_->requestEvent(PowerEvent::POWER_ON_REQUEST);
}

bool PowerMonitor::requestPowerOff()
{
    return impl_->requestEvent(PowerEvent::POWER_OFF_REQUEST);
}

bool PowerMonitor::requestSleep()
{
    return impl_->requestEvent(PowerEvent::SLEEP_REQUEST);
}

bool PowerMonitor::requestWake()
{
    return impl_->requestEvent(PowerEvent::WAKE_REQUEST);
}
}  // namespace Power
