#include "battery_estimator.hpp"

namespace Power
{
namespace
{
struct OcvPoint
{
    int pack_mv;
    int percent;
};

/* Representative single-cell Li-ion open-circuit-voltage curve. The filter
 * and the persistence timer absorb load steps; this table only turns the
 * filtered pack voltage into an approximate charge percentage. */
constexpr OcvPoint kOcvCurve[] = {
    {4200, 100},
    {4150, 95},
    {4100, 90},
    {4050, 85},
    {4000, 80},
    {3950, 70},
    {3900, 60},
    {3850, 50},
    {3800, 40},
    {3750, 30},
    {3700, 20},
    {3650, 15},
    {3600, 10},
    {3500, 5},
    {3400, 2},
    {3000, 0},
};

int estimatePercent(const int filtered_mv)
{
    if (filtered_mv >= kOcvCurve[0].pack_mv)
    {
        return 100;
    }
    if (filtered_mv <= kOcvCurve[sizeof(kOcvCurve) / sizeof(kOcvCurve[0]) - 1].pack_mv)
    {
        return 0;
    }

    for (size_t i = 0; i + 1 < sizeof(kOcvCurve) / sizeof(kOcvCurve[0]); ++i)
    {
        const OcvPoint& high = kOcvCurve[i];
        const OcvPoint& low = kOcvCurve[i + 1];
        if (filtered_mv <= high.pack_mv && filtered_mv >= low.pack_mv)
        {
            const int span_mv = high.pack_mv - low.pack_mv;
            const int span_percent = high.percent - low.percent;
            const int offset_mv = filtered_mv - low.pack_mv;
            return low.percent
                + (offset_mv * span_percent + span_mv / 2) / span_mv;
        }
    }

    return 0;
}

}  // namespace

BatteryEstimator::BatteryEstimator(const PowerConfig& config)
    : config_(config)
{
    window_.fill(0);
}

void BatteryEstimator::resetFilter()
{
    window_.fill(0);
    window_count_ = 0;
    window_head_ = 0;
    window_sum_ = 0;
}

void BatteryEstimator::pushSample(const int battery_mv)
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

void BatteryEstimator::updateLevel(const int percent)
{
    const int critical = config_.battery_critical_percent;
    const int low = config_.battery_low_percent;
    const int critical_recovery = config_.battery_critical_recovery_percent;
    const int low_recovery = config_.battery_low_recovery_percent;

    switch (level_)
    {
        case BatteryLevel::UNKNOWN:
            if (percent <= critical)
            {
                level_ = BatteryLevel::CRITICAL;
            }
            else if (percent <= low)
            {
                level_ = BatteryLevel::LOW;
            }
            else
            {
                level_ = BatteryLevel::NORMAL;
            }
            break;
        case BatteryLevel::NORMAL:
            if (percent <= critical)
            {
                level_ = BatteryLevel::CRITICAL;
            }
            else if (percent <= low)
            {
                level_ = BatteryLevel::LOW;
            }
            break;
        case BatteryLevel::LOW:
            if (percent >= low_recovery)
            {
                level_ = BatteryLevel::NORMAL;
            }
            else if (percent <= critical)
            {
                level_ = BatteryLevel::CRITICAL;
            }
            break;
        case BatteryLevel::CRITICAL:
            if (percent >= critical_recovery)
            {
                level_ = percent >= low_recovery ? BatteryLevel::NORMAL
                                                 : BatteryLevel::LOW;
            }
            break;
        default:
            level_ = BatteryLevel::UNKNOWN;
            break;
    }
}

void BatteryEstimator::updateCriticalPersistence(const uint64_t now_ms, const bool charging)
{
    if (charging || level_ != BatteryLevel::CRITICAL)
    {
        critical_timing_ = false;
        critical_started_ms_ = 0;
        auto_shutdown_eligible_ = false;
        snapshot_.critical_low_elapsed_ms = 0;
        snapshot_.auto_shutdown_eligible = false;
        return;
    }

    if (!critical_timing_ || now_ms < critical_started_ms_)
    {
        critical_timing_ = true;
        critical_started_ms_ = now_ms;
    }

    const uint64_t elapsed_ms = now_ms - critical_started_ms_;
    snapshot_.critical_low_elapsed_ms = elapsed_ms;
    if (elapsed_ms >= config_.critical_low_persist_ms)
    {
        auto_shutdown_eligible_ = true;
    }
    snapshot_.auto_shutdown_eligible = auto_shutdown_eligible_;
}

void BatteryEstimator::update(const bool read_ok,
                            const int battery_mv,
                            const uint64_t now_ms,
                            const bool charging)
{
    const bool pack_in_range =
        read_ok && battery_mv >= config_.battery_present_min_mv
        && battery_mv <= config_.battery_present_max_mv;

    if (!pack_in_range)
    {
        /* Missing battery, disconnected divider or an out-of-range reading is
         * not evidence of low charge. Forget the episode; never auto-shutdown
         * from a voltage glitch or a collapsing rail (the MCU will reset/power
         * off by itself if it truly has no energy left). */
        resetFilter();
        level_ = BatteryLevel::UNKNOWN;
        critical_timing_ = false;
        critical_started_ms_ = 0;
        auto_shutdown_eligible_ = false;
        snapshot_ = BatterySnapshot();
        snapshot_.raw_mv = battery_mv;
        return;
    }

    pushSample(battery_mv);
    const int filtered_mv = static_cast<int>(window_sum_ / window_count_);
    const int percent = estimatePercent(filtered_mv);

    updateLevel(percent);
    updateCriticalPersistence(now_ms, charging);

    snapshot_.valid = true;
    snapshot_.raw_mv = battery_mv;
    snapshot_.filtered_mv = filtered_mv;
    snapshot_.percent = percent;
    snapshot_.level = level_;
}

const BatterySnapshot& BatteryEstimator::snapshot() const
{
    return snapshot_;
}
}  // namespace Power
