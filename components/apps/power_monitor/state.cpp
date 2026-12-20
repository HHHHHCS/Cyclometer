#include "state.hpp"

namespace Power
{
namespace
{
class BootState final : public State
{
    public:
        PowerState id() const override
        {
            return PowerState::BOOT;
        }

        const char* name() const override
        {
            return "BOOT";
        }

        void onEvent(StateContext& context, const PowerEvent event) const override
        {
            if (event == PowerEvent::BOOT_READY)
            {
                if (context.isCriticalBattery() && !context.isCharging())
                {
                    context.requestTransition(PowerState::SHUTDOWN_PREPARING);
                }
                else
                {
                    context.requestTransition(PowerState::ACTIVE);
                }
            }
            else if (event == PowerEvent::POWER_OFF_REQUEST)
            {
                context.requestTransition(PowerState::SHUTDOWN_PREPARING);
            }
        }
};

class ActiveState final : public State
{
    public:
        PowerState id() const override
        {
            return PowerState::ACTIVE;
        }

        const char* name() const override
        {
            return "ACTIVE";
        }

        void onEvent(StateContext& context, const PowerEvent event) const override
        {
            switch (event)
            {
                case PowerEvent::SLEEP_REQUEST:
                {
                    context.requestTransition(PowerState::SLEEP_PREPARING);
                    break;
                }
                case PowerEvent::POWER_OFF_REQUEST:
                {
                    context.requestTransition(PowerState::SHUTDOWN_PREPARING);
                    break;
                }
                case PowerEvent::CRITICAL_BATTERY:
                {
                    if (context.isCriticalBattery() && !context.isCharging())
                    {
                        context.requestTransition(PowerState::SHUTDOWN_PREPARING);
                    }
                    break;
                }
                default:
                {
                    break;
                }
            }
        }
};

class SleepPreparingState final : public State
{
    public:
        PowerState id() const override
        {
            return PowerState::SLEEP_PREPARING;
        }

        const char* name() const override
        {
            return "SLEEP_PREPARING";
        }

        void onEvent(StateContext& context, const PowerEvent event) const override
        {
            switch (event)
            {
                case PowerEvent::SLEEP_READY:
                {
                    context.requestTransition(PowerState::SLEEPING);
                    break;
                }
                case PowerEvent::SLEEP_FAILED:
                case PowerEvent::WAKE_REQUEST:
                {
                    context.requestTransition(PowerState::WAKE_PREPARING);
                    break;
                }
                case PowerEvent::POWER_OFF_REQUEST:
                {
                    context.requestTransition(PowerState::SHUTDOWN_PREPARING);
                    break;
                }
                case PowerEvent::CRITICAL_BATTERY:
                {
                    if (context.isCriticalBattery() && !context.isCharging())
                    {
                        context.requestTransition(PowerState::SHUTDOWN_PREPARING);
                    }
                    break;
                }
                default:
                {
                    break;
                }
            }
        }
};

class SleepingState final : public State
{
    public:
        PowerState id() const override
        {
            return PowerState::SLEEPING;
        }

        const char* name() const override
        {
            return "SLEEPING";
        }

        void onEvent(StateContext& context, const PowerEvent event) const override
        {
            switch (event)
            {
                case PowerEvent::WAKE_REQUEST:
                case PowerEvent::SLEEP_FAILED:
                {
                    context.requestTransition(PowerState::WAKE_PREPARING);
                    break;
                }
                case PowerEvent::POWER_OFF_REQUEST:
                {
                    context.requestTransition(PowerState::SHUTDOWN_PREPARING);
                    break;
                }
                case PowerEvent::CRITICAL_BATTERY:
                {
                    if (context.isCriticalBattery() && !context.isCharging())
                    {
                        context.requestTransition(PowerState::SHUTDOWN_PREPARING);
                    }
                    break;
                }
                default:
                {
                    break;
                }
            }
        }
};

class WakePreparingState final : public State
{
    public:
        PowerState id() const override
        {
            return PowerState::WAKE_PREPARING;
        }

        const char* name() const override
        {
            return "WAKE_PREPARING";
        }

        void onEvent(StateContext& context, const PowerEvent event) const override
        {
            switch (event)
            {
                case PowerEvent::WAKE_READY:
                {
                    context.requestTransition(PowerState::ACTIVE);
                    break;
                }
                case PowerEvent::POWER_OFF_REQUEST:
                {
                    context.requestTransition(PowerState::SHUTDOWN_PREPARING);
                    break;
                }
                case PowerEvent::CRITICAL_BATTERY:
                {
                    if (context.isCriticalBattery() && !context.isCharging())
                    {
                        context.requestTransition(PowerState::SHUTDOWN_PREPARING);
                    }
                    break;
                }
                default:
                {
                    break;
                }
            }
        }
};

class ShutdownPreparingState final : public State
{
    public:
        PowerState id() const override
        {
            return PowerState::SHUTDOWN_PREPARING;
        }

        const char* name() const override
        {
            return "SHUTDOWN_PREPARING";
        }

        void onEvent(StateContext& context, const PowerEvent event) const override
        {
            switch (event)
            {
                case PowerEvent::SHUTDOWN_READY:
                {
                    context.requestTransition(PowerState::OFF);
                    break;
                }
                case PowerEvent::SHUTDOWN_FAILED:
                case PowerEvent::POWER_ON_REQUEST:
                {
                    context.requestTransition(PowerState::ACTIVE);
                    break;
                }
                default:
                {
                    break;
                }
            }
        }
};

class OffState final : public State
{
    public:
        PowerState id() const override
        {
            return PowerState::OFF;
        }

        const char* name() const override
        {
            return "OFF";
        }

        void onEvent(StateContext& context, const PowerEvent event) const override
        {
            if (event == PowerEvent::POWER_ON_REQUEST)
            {
                context.requestTransition(PowerState::BOOT);
            }
        }
};

const BootState g_boot_state;
const ActiveState g_active_state;
const SleepPreparingState g_sleep_preparing_state;
const SleepingState g_sleeping_state;
const WakePreparingState g_wake_preparing_state;
const ShutdownPreparingState g_shutdown_preparing_state;
const OffState g_off_state;
}  // namespace

const State& stateFor(const PowerState state)
{
    switch (state)
    {
        case PowerState::ACTIVE:
            return g_active_state;
        case PowerState::SLEEP_PREPARING:
            return g_sleep_preparing_state;
        case PowerState::SLEEPING:
            return g_sleeping_state;
        case PowerState::WAKE_PREPARING:
            return g_wake_preparing_state;
        case PowerState::SHUTDOWN_PREPARING:
            return g_shutdown_preparing_state;
        case PowerState::OFF:
            return g_off_state;
        case PowerState::BOOT:
        default:
            return g_boot_state;
    }
}

const char* powerEventName(const PowerEvent event)
{
    switch (event)
    {
        case PowerEvent::BOOT_READY:
            return "BOOT_READY";
        case PowerEvent::POWER_ON_REQUEST:
            return "POWER_ON_REQUEST";
        case PowerEvent::POWER_OFF_REQUEST:
            return "POWER_OFF_REQUEST";
        case PowerEvent::SLEEP_REQUEST:
            return "SLEEP_REQUEST";
        case PowerEvent::SLEEP_READY:
            return "SLEEP_READY";
        case PowerEvent::SLEEP_FAILED:
            return "SLEEP_FAILED";
        case PowerEvent::WAKE_REQUEST:
            return "WAKE_REQUEST";
        case PowerEvent::WAKE_READY:
            return "WAKE_READY";
        case PowerEvent::SHUTDOWN_READY:
            return "SHUTDOWN_READY";
        case PowerEvent::SHUTDOWN_FAILED:
            return "SHUTDOWN_FAILED";
        case PowerEvent::CRITICAL_BATTERY:
            return "CRITICAL_BATTERY";
        default:
            return "UNKNOWN";
    }
}
}  // namespace Power
