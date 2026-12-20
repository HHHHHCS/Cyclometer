#pragma once

#include <array>
#include <cstdint>

#include "power_monitor/power_monitor.h"

namespace Power
{
struct BatterySnapshot
{
    bool valid = false;
    int raw_mv = 0;
    int filtered_mv = 0;
    int percent = -1;
    BatteryLevel level = BatteryLevel::UNKNOWN;
    bool auto_shutdown_eligible = false;
    uint64_t critical_low_elapsed_ms = 0;
};

/*
 * Pure battery-charge policy (no hardware access, host-testable).
 *
 * Pack voltage is filtered and converted to an approximate state-of-charge
 * percentage. Levels and automatic shutdown are decided from that charge:
 * critical charge must stay continuous for critical_low_persist_ms while not
 * charging before auto-shutdown becomes eligible. A single low/fast-dropping
 * voltage sample is never a shutdown criterion, and readings outside the
 * configured usable pack window are treated as no-battery/unknown instead of
 * critical charge.
 */
class BatteryEstimator final
{
    public:
        explicit BatteryEstimator(const PowerConfig& config);

        void update(bool read_ok, int battery_mv, uint64_t now_ms, bool charging);
        const BatterySnapshot& snapshot() const;

    private:
        void resetFilter();
        void pushSample(int battery_mv);
        void updateLevel(int percent);
        void updateCriticalPersistence(uint64_t now_ms, bool charging);

        PowerConfig config_;
        std::array<int, 32> window_{};
        uint8_t window_count_ = 0;
        uint8_t window_head_ = 0;
        int64_t window_sum_ = 0;

        BatteryLevel level_ = BatteryLevel::UNKNOWN;
        bool critical_timing_ = false;
        uint64_t critical_started_ms_ = 0;
        bool auto_shutdown_eligible_ = false;
        BatterySnapshot snapshot_;
};
}  // namespace Power
