#pragma once

#include <cstdint>

#include "power_monitor/power_monitor.h"

namespace Power
{
struct ChargerConfig
{
    ChargeActiveLevel active_level = ChargeActiveLevel::UNKNOWN;
    uint8_t debounce_samples = 3;
};

struct ChargerSnapshot
{
    ChargeStatus status = ChargeStatus::UNKNOWN;
    bool valid = false;
    bool last_read_ok = false;
    int raw_level = 0;
    uint64_t stable_since_ms = 0;
    uint64_t transitions = 0;
};

/*
 * Pure charge-status policy. Hardware sampling stays in PowerMonitor; this
 * class classifies a 0/1 pin level with a configured active polarity and only
 * commits a new status after consecutive identical samples. A failed read
 * preserves the last confirmed status and does not advance the candidate.
 */
class ChargerManager final
{
    public:
        explicit ChargerManager(const ChargerConfig& config = ChargerConfig());

        ChargerSnapshot update(bool read_ok, int raw_level, uint64_t now_ms);
        const ChargerSnapshot& snapshot() const
        {
            return snapshot_;
        }

        void reset();

    private:
        ChargeStatus classify(int raw_level) const;

        ChargerConfig config_;
        ChargerSnapshot snapshot_;
        ChargeStatus candidate_ = ChargeStatus::UNKNOWN;
        uint8_t candidate_samples_ = 0;
};
}  // namespace Power
