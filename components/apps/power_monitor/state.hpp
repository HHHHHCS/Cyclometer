#pragma once

#include <cstdint>

#include "power_monitor/power_monitor.h"

namespace Power
{
enum class PowerEvent : uint8_t
{
    BOOT_READY = 0,
    POWER_ON_REQUEST,
    POWER_OFF_REQUEST,
    SLEEP_REQUEST,
    SLEEP_READY,
    SLEEP_FAILED,
    WAKE_REQUEST,
    WAKE_READY,
    SHUTDOWN_READY,
    SHUTDOWN_FAILED,
    CRITICAL_BATTERY,
};

/*
 * State classes read only the facts they need and request a transition; they
 * never touch hardware. Fsm applies a requested transition after the current
 * state's handler returns, so a State is never destroyed or replaced while its
 * own method is still executing.
 */
class StateContext
{
    public:
        virtual ~StateContext() = default;

        virtual bool isCharging() const = 0;
        /* True only after the charge policy has confirmed a sustained
         * critical-low-charge episode; a low voltage sample alone is not
         * sufficient to request automatic shutdown. */
        virtual bool isCriticalBattery() const = 0;
        virtual void requestTransition(PowerState target) = 0;
};

class State
{
    public:
        virtual ~State() = default;

        virtual PowerState id() const = 0;
        virtual const char* name() const = 0;

        virtual void onEnter(StateContext& context) const
        {
            (void)context;
        }

        virtual void onExit(StateContext& context) const
        {
            (void)context;
        }

        virtual void onEvent(StateContext& context, PowerEvent event) const = 0;

        virtual void onTick(StateContext& context, uint64_t now_ms) const
        {
            (void)context;
            (void)now_ms;
        }
};

const State& stateFor(PowerState state);
const char* powerEventName(PowerEvent event);
}  // namespace Power
