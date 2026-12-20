#pragma once

#include <cstdint>
#include <optional>

#include "power_monitor/power_monitor.h"
#include "state.hpp"

namespace Power
{
struct Transition
{
    bool changed = false;
    PowerState from = PowerState::BOOT;
    PowerState to = PowerState::BOOT;
};

/*
 * Minimal State-pattern driver. It owns the current State pointer and applies
 * a transition requested by a State only after that State's handler returns.
 * Hardware effects are deliberately outside Fsm; PowerMonitor reacts to
 * lastTransition().
 */
class Fsm final
{
    public:
        explicit Fsm(StateContext& context);

        void start();
        bool dispatch(PowerEvent event);
        bool tick(uint64_t now_ms);

        void requestTransition(PowerState target);
        PowerState currentState() const;
        const Transition& lastTransition() const
        {
            return last_transition_;
        }

        uint64_t transitionCount() const
        {
            return transition_count_;
        }

    private:
        bool applyPendingTransition();

        StateContext& context_;
        const State* current_ = nullptr;
        std::optional<PowerState> pending_;
        Transition last_transition_;
        uint64_t transition_count_ = 0;
};
}  // namespace Power
