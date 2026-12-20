#include "charger_manager.hpp"

namespace Power
{
ChargerManager::ChargerManager(const ChargerConfig& config)
    : config_(config)
{
    if (config_.debounce_samples == 0)
    {
        config_.debounce_samples = 1;
    }
    reset();
}

void ChargerManager::reset()
{
    snapshot_ = ChargerSnapshot();
    candidate_ = ChargeStatus::UNKNOWN;
    candidate_samples_ = 0;
}

ChargeStatus ChargerManager::classify(const int raw_level) const
{
    if (raw_level != 0 && raw_level != 1)
    {
        return ChargeStatus::UNKNOWN;
    }

    switch (config_.active_level)
    {
        case ChargeActiveLevel::ACTIVE_LOW:
            return raw_level == 0 ? ChargeStatus::CHARGING : ChargeStatus::NOT_CHARGING;
        case ChargeActiveLevel::ACTIVE_HIGH:
            return raw_level == 1 ? ChargeStatus::CHARGING : ChargeStatus::NOT_CHARGING;
        case ChargeActiveLevel::UNKNOWN:
        default:
            return ChargeStatus::UNKNOWN;
    }
}

ChargerSnapshot ChargerManager::update(const bool read_ok,
                                       const int raw_level,
                                       const uint64_t now_ms)
{
    snapshot_.last_read_ok = read_ok && (raw_level == 0 || raw_level == 1);
    if (!snapshot_.last_read_ok)
    {
        return snapshot_;
    }

    snapshot_.raw_level = raw_level;
    const ChargeStatus observed = classify(raw_level);
    if (observed == ChargeStatus::UNKNOWN)
    {
        /* A valid pin level with no known polarity cannot confirm a status. */
        candidate_ = ChargeStatus::UNKNOWN;
        candidate_samples_ = 0;
        return snapshot_;
    }

    if (snapshot_.valid && observed == snapshot_.status)
    {
        candidate_ = observed;
        candidate_samples_ = 0;
        return snapshot_;
    }

    if (candidate_ == observed)
    {
        if (candidate_samples_ < 0xFFu)
        {
            candidate_samples_++;
        }
    }
    else
    {
        candidate_ = observed;
        candidate_samples_ = 1;
    }

    if (candidate_samples_ >= config_.debounce_samples)
    {
        snapshot_.status = observed;
        snapshot_.valid = true;
        snapshot_.stable_since_ms = now_ms;
        snapshot_.transitions++;
        candidate_samples_ = 0;
    }

    return snapshot_;
}
}  // namespace Power
