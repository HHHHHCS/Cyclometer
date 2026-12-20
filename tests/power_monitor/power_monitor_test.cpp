#include <cstdint>
#include <cstdio>
#include <cstring>

#include "battery_estimator.hpp"
#include "charger_manager.hpp"
#include "fsm.hpp"
#include "state.hpp"

namespace
{
int g_failures = 0;
int g_checks = 0;

void check(const bool condition, const char* const expression, const int line)
{
    g_checks++;
    if (!condition)
    {
        g_failures++;
        std::printf("FAIL line %d: %s\n", line, expression);
    }
}

#define CHECK(expression) check((expression), #expression, __LINE__)

class FakeContext final : public Power::StateContext
{
    public:
        bool charging = false;
        bool critical = false;
        Power::Fsm* fsm = nullptr;

        bool isCharging() const override
        {
            return charging;
        }

        bool isCriticalBattery() const override
        {
            return critical;
        }

        void requestTransition(const Power::PowerState target) override
        {
            if (fsm != nullptr)
            {
                fsm->requestTransition(target);
            }
        }
};

void testChargerManager()
{
    using Power::ChargeActiveLevel;
    using Power::ChargeStatus;
    using Power::ChargerConfig;
    using Power::ChargerManager;

    ChargerManager unknown(ChargerConfig{ChargeActiveLevel::UNKNOWN, 3});
    Power::ChargerSnapshot snapshot = unknown.update(true, 0, 100);
    CHECK(!snapshot.valid);
    CHECK(snapshot.status == ChargeStatus::UNKNOWN);
    snapshot = unknown.update(true, 0, 200);
    snapshot = unknown.update(true, 0, 300);
    snapshot = unknown.update(true, 0, 400);
    CHECK(!snapshot.valid);
    CHECK(snapshot.transitions == 0);

    ChargerManager manager(ChargerConfig{ChargeActiveLevel::ACTIVE_LOW, 3});
    snapshot = manager.update(true, 1, 0);
    CHECK(!snapshot.valid);
    snapshot = manager.update(true, 1, 250);
    CHECK(!snapshot.valid);
    snapshot = manager.update(true, 1, 500);
    CHECK(snapshot.valid);
    CHECK(snapshot.status == ChargeStatus::NOT_CHARGING);
    CHECK(snapshot.stable_since_ms == 500);
    CHECK(snapshot.transitions == 1);

    snapshot = manager.update(false, 0, 750);
    CHECK(snapshot.valid);
    CHECK(!snapshot.last_read_ok);
    CHECK(snapshot.status == ChargeStatus::NOT_CHARGING);
    CHECK(snapshot.raw_level == 1);

    /* A two-sample low pulse is shorter than the three-sample debounce. */
    snapshot = manager.update(true, 0, 1000);
    snapshot = manager.update(true, 0, 1250);
    CHECK(snapshot.status == ChargeStatus::NOT_CHARGING);
    snapshot = manager.update(true, 1, 1500);
    snapshot = manager.update(true, 0, 1750);
    snapshot = manager.update(true, 0, 2000);
    CHECK(snapshot.status == ChargeStatus::NOT_CHARGING);
    snapshot = manager.update(true, 0, 2250);
    CHECK(snapshot.valid);
    CHECK(snapshot.status == ChargeStatus::CHARGING);
    CHECK(snapshot.stable_since_ms == 2250);
    CHECK(snapshot.transitions == 2);

    snapshot = manager.update(true, 0, 2500);
    CHECK(snapshot.status == ChargeStatus::CHARGING);
    CHECK(snapshot.transitions == 2);

    snapshot = manager.update(true, 2, 2750);
    CHECK(!snapshot.last_read_ok);
    CHECK(snapshot.status == ChargeStatus::CHARGING);

    ChargerManager fast(ChargerConfig{ChargeActiveLevel::ACTIVE_HIGH, 0});
    snapshot = fast.update(true, 1, 10);
    CHECK(snapshot.valid);
    CHECK(snapshot.status == ChargeStatus::CHARGING);
    snapshot = fast.update(true, 0, 20);
    CHECK(snapshot.status == ChargeStatus::NOT_CHARGING);
    snapshot = fast.update(true, 0, 30);
    CHECK(snapshot.status == ChargeStatus::NOT_CHARGING);
}

Power::PowerConfig singleSampleBatteryConfig()
{
    Power::PowerConfig config;
    config.voltage_filter_samples = 1;
    config.critical_low_persist_ms = 5000;
    return config;
}

void testBatteryChargeEstimateAndPackWindow()
{
    using Power::BatteryLevel;
    using Power::BatteryEstimator;

    BatteryEstimator monitor(singleSampleBatteryConfig());
    monitor.update(true, 4334, 0, false);
    CHECK(monitor.snapshot().valid);
    CHECK(monitor.snapshot().percent == 100);
    CHECK(monitor.snapshot().level == BatteryLevel::NORMAL);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);

    /* Low voltage alone is a charge classification, never an immediate
     * shutdown trigger. */
    monitor.update(true, 3500, 1000, false);
    CHECK(monitor.snapshot().valid);
    CHECK(monitor.snapshot().percent == 5);
    CHECK(monitor.snapshot().level == BatteryLevel::CRITICAL);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);

    /* Below the usable single-cell pack window means battery absent/unknown,
     * not zero-percent critical charge. */
    monitor.update(true, 638, 2000, false);
    CHECK(!monitor.snapshot().valid);
    CHECK(monitor.snapshot().raw_mv == 638);
    CHECK(monitor.snapshot().filtered_mv == 0);
    CHECK(monitor.snapshot().percent == -1);
    CHECK(monitor.snapshot().level == BatteryLevel::UNKNOWN);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);

    monitor.update(true, 2499, 3000, false);
    CHECK(!monitor.snapshot().valid);
    CHECK(monitor.snapshot().percent == -1);
    monitor.update(true, 4501, 4000, false);
    CHECK(!monitor.snapshot().valid);
    monitor.update(true, 2500, 5000, false);
    CHECK(monitor.snapshot().valid);
    CHECK(monitor.snapshot().percent == 0);
    CHECK(monitor.snapshot().level == BatteryLevel::CRITICAL);
    monitor.update(true, 3700, 6000, false);
    CHECK(monitor.snapshot().percent == 20);
    CHECK(monitor.snapshot().level == BatteryLevel::LOW);
    monitor.update(true, 3800, 7000, false);
    CHECK(monitor.snapshot().percent == 40);
    CHECK(monitor.snapshot().level == BatteryLevel::NORMAL);
}

void testCriticalChargePersistence()
{
    using Power::BatteryLevel;
    using Power::BatteryEstimator;

    BatteryEstimator monitor(singleSampleBatteryConfig());
    monitor.update(true, 4100, 0, false);
    CHECK(monitor.snapshot().level == BatteryLevel::NORMAL);

    monitor.update(true, 3450, 1000, false);
    CHECK(monitor.snapshot().level == BatteryLevel::CRITICAL);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);

    /* Between the critical threshold and its recovery threshold the critical
     * episode remains continuous, so the persistence timer keeps running. */
    monitor.update(true, 3550, 2000, false);
    CHECK(monitor.snapshot().percent == 8);
    CHECK(monitor.snapshot().level == BatteryLevel::CRITICAL);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 1000);

    monitor.update(true, 3400, 5999, false);
    CHECK(monitor.snapshot().level == BatteryLevel::CRITICAL);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 4999);

    monitor.update(true, 3400, 6000, false);
    CHECK(monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 5000);

    monitor.update(true, 3400, 7000, false);
    CHECK(monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 6000);

    /* Recovering above the critical recovery threshold ends the episode and
     * withdraws shutdown eligibility. */
    monitor.update(true, 3600, 8000, false);
    CHECK(monitor.snapshot().percent == 10);
    CHECK(monitor.snapshot().level == BatteryLevel::LOW);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);
}

void testTransientAndInvalidSamplesDoNotShutdown()
{
    using Power::BatteryLevel;
    using Power::BatteryEstimator;

    BatteryEstimator monitor(singleSampleBatteryConfig());
    monitor.update(true, 4100, 0, false);
    monitor.update(true, 3450, 1000, false);
    CHECK(monitor.snapshot().level == BatteryLevel::CRITICAL);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);

    /* A short dip is interrupted by recovery long before the persistence
     * window expires. */
    monitor.update(true, 3700, 2000, false);
    CHECK(monitor.snapshot().level == BatteryLevel::LOW);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);

    monitor.update(true, 3450, 3000, false);
    monitor.update(true, 3400, 7000, false);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 4000);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);

    /* A fast rail drop below the valid pack window does not accumulate
     * critical time and is not treated as low charge. */
    monitor.update(true, 638, 8000, false);
    CHECK(!monitor.snapshot().valid);
    CHECK(monitor.snapshot().level == BatteryLevel::UNKNOWN);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);

    monitor.update(true, 3450, 9000, false);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    monitor.update(true, 3450, 14000, false);
    CHECK(monitor.snapshot().auto_shutdown_eligible);
}

void testChargingResetsCriticalPersistence()
{
    using Power::BatteryLevel;
    using Power::BatteryEstimator;

    BatteryEstimator monitor(singleSampleBatteryConfig());
    monitor.update(true, 4100, 0, false);
    monitor.update(true, 3450, 1000, false);
    monitor.update(true, 3450, 3000, false);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 2000);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);

    /* Charging pauses/resets the critical duration even though the charge
     * estimate still reads critically low. */
    monitor.update(true, 3450, 4000, true);
    CHECK(monitor.snapshot().level == BatteryLevel::CRITICAL);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);

    monitor.update(true, 3450, 5000, false);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    monitor.update(true, 3450, 9999, false);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    monitor.update(true, 3450, 10000, false);
    CHECK(monitor.snapshot().auto_shutdown_eligible);

    /* Charging can still withdraw a previously matured shutdown request. */
    monitor.update(true, 3450, 11000, true);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);
}

void testBatteryVoltageFilterDelaysClassification()
{
    using Power::BatteryLevel;
    using Power::BatteryEstimator;

    Power::PowerConfig config = singleSampleBatteryConfig();
    config.voltage_filter_samples = 4;
    BatteryEstimator monitor(config);
    monitor.update(true, 4100, 0, false);
    monitor.update(true, 4100, 1000, false);
    monitor.update(true, 4100, 2000, false);
    monitor.update(true, 4100, 3000, false);
    CHECK(monitor.snapshot().filtered_mv == 4100);
    CHECK(monitor.snapshot().level == BatteryLevel::NORMAL);

    monitor.update(true, 3400, 4000, false);
    CHECK(monitor.snapshot().filtered_mv == 3925);
    CHECK(monitor.snapshot().level != BatteryLevel::CRITICAL);
    CHECK(monitor.snapshot().critical_low_elapsed_ms == 0);
    CHECK(!monitor.snapshot().auto_shutdown_eligible);
}

void startFsm(Power::Fsm& fsm, FakeContext& context)
{
    context.fsm = &fsm;
    fsm.start();
}

void testFsmBasicLifecycle()
{
    using Power::PowerEvent;
    using Power::PowerState;

    FakeContext context;
    Power::Fsm fsm(context);
    startFsm(fsm, context);
    CHECK(fsm.currentState() == PowerState::BOOT);
    CHECK(std::strcmp(Power::stateFor(PowerState::BOOT).name(), "BOOT") == 0);

    CHECK(fsm.dispatch(PowerEvent::BOOT_READY));
    CHECK(fsm.currentState() == PowerState::ACTIVE);
    CHECK(fsm.lastTransition().from == PowerState::BOOT);
    CHECK(fsm.lastTransition().to == PowerState::ACTIVE);
    CHECK(fsm.transitionCount() == 1);

    CHECK(fsm.dispatch(PowerEvent::SLEEP_REQUEST));
    CHECK(fsm.currentState() == PowerState::SLEEP_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::SLEEP_READY));
    CHECK(fsm.currentState() == PowerState::SLEEPING);
    CHECK(fsm.dispatch(PowerEvent::WAKE_REQUEST));
    CHECK(fsm.currentState() == PowerState::WAKE_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::WAKE_READY));
    CHECK(fsm.currentState() == PowerState::ACTIVE);

    CHECK(fsm.dispatch(PowerEvent::POWER_OFF_REQUEST));
    CHECK(fsm.currentState() == PowerState::SHUTDOWN_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::SHUTDOWN_FAILED));
    CHECK(fsm.currentState() == PowerState::ACTIVE);

    CHECK(fsm.dispatch(PowerEvent::POWER_OFF_REQUEST));
    CHECK(fsm.currentState() == PowerState::SHUTDOWN_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::SHUTDOWN_READY));
    CHECK(fsm.currentState() == PowerState::OFF);
    CHECK(!fsm.dispatch(PowerEvent::SLEEP_REQUEST));
    CHECK(fsm.currentState() == PowerState::OFF);
    CHECK(fsm.dispatch(PowerEvent::POWER_ON_REQUEST));
    CHECK(fsm.currentState() == PowerState::BOOT);
    CHECK(fsm.dispatch(PowerEvent::BOOT_READY));
    CHECK(fsm.currentState() == PowerState::ACTIVE);
    CHECK(fsm.transitionCount() == 11);
}

void testFsmBatteryAndCancelPaths()
{
    using Power::PowerEvent;
    using Power::PowerState;

    FakeContext context;
    Power::Fsm fsm(context);
    startFsm(fsm, context);

    context.critical = true;
    context.charging = true;
    CHECK(fsm.dispatch(PowerEvent::BOOT_READY));
    CHECK(fsm.currentState() == PowerState::ACTIVE);

    CHECK(!fsm.dispatch(PowerEvent::CRITICAL_BATTERY));
    CHECK(fsm.currentState() == PowerState::ACTIVE);

    context.charging = false;
    CHECK(fsm.dispatch(PowerEvent::CRITICAL_BATTERY));
    CHECK(fsm.currentState() == PowerState::SHUTDOWN_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::POWER_ON_REQUEST));
    CHECK(fsm.currentState() == PowerState::ACTIVE);

    CHECK(fsm.dispatch(PowerEvent::SLEEP_REQUEST));
    CHECK(fsm.currentState() == PowerState::SLEEP_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::POWER_OFF_REQUEST));
    CHECK(fsm.currentState() == PowerState::SHUTDOWN_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::SHUTDOWN_FAILED));
    CHECK(fsm.currentState() == PowerState::ACTIVE);

    CHECK(fsm.dispatch(PowerEvent::SLEEP_REQUEST));
    CHECK(fsm.dispatch(PowerEvent::SLEEP_FAILED));
    CHECK(fsm.currentState() == PowerState::WAKE_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::WAKE_READY));
    CHECK(fsm.currentState() == PowerState::ACTIVE);

    CHECK(fsm.dispatch(PowerEvent::SLEEP_REQUEST));
    CHECK(fsm.dispatch(PowerEvent::SLEEP_READY));
    CHECK(fsm.currentState() == PowerState::SLEEPING);
    CHECK(fsm.dispatch(PowerEvent::SLEEP_FAILED));
    CHECK(fsm.currentState() == PowerState::WAKE_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::WAKE_READY));
    CHECK(fsm.currentState() == PowerState::ACTIVE);

    CHECK(fsm.dispatch(PowerEvent::SLEEP_REQUEST));
    CHECK(fsm.dispatch(PowerEvent::WAKE_REQUEST));
    CHECK(fsm.currentState() == PowerState::WAKE_PREPARING);
    CHECK(fsm.dispatch(PowerEvent::WAKE_READY));
    CHECK(fsm.currentState() == PowerState::ACTIVE);

    FakeContext boot_context;
    boot_context.critical = true;
    Power::Fsm boot_fsm(boot_context);
    startFsm(boot_fsm, boot_context);
    CHECK(boot_fsm.dispatch(PowerEvent::BOOT_READY));
    CHECK(boot_fsm.currentState() == PowerState::SHUTDOWN_PREPARING);
    CHECK(boot_fsm.dispatch(PowerEvent::SHUTDOWN_FAILED));
    CHECK(boot_fsm.currentState() == PowerState::ACTIVE);

    FakeContext boot_charging_context;
    boot_charging_context.critical = true;
    boot_charging_context.charging = true;
    Power::Fsm boot_charging_fsm(boot_charging_context);
    startFsm(boot_charging_fsm, boot_charging_context);
    CHECK(boot_charging_fsm.dispatch(PowerEvent::BOOT_READY));
    CHECK(boot_charging_fsm.currentState() == PowerState::ACTIVE);
}

void testStateAndEventTables()
{
    using Power::PowerEvent;
    using Power::PowerState;

    const PowerState states[] = {
        PowerState::BOOT,
        PowerState::ACTIVE,
        PowerState::SLEEP_PREPARING,
        PowerState::SLEEPING,
        PowerState::WAKE_PREPARING,
        PowerState::SHUTDOWN_PREPARING,
        PowerState::OFF,
    };
    for (const PowerState state : states)
    {
        const Power::State& object = Power::stateFor(state);
        CHECK(object.id() == state);
        CHECK(object.name() != nullptr);
        CHECK(std::strlen(object.name()) > 0);
    }

    const PowerEvent events[] = {
        PowerEvent::BOOT_READY,
        PowerEvent::POWER_ON_REQUEST,
        PowerEvent::POWER_OFF_REQUEST,
        PowerEvent::SLEEP_REQUEST,
        PowerEvent::SLEEP_READY,
        PowerEvent::SLEEP_FAILED,
        PowerEvent::WAKE_REQUEST,
        PowerEvent::WAKE_READY,
        PowerEvent::SHUTDOWN_READY,
        PowerEvent::SHUTDOWN_FAILED,
        PowerEvent::CRITICAL_BATTERY,
    };
    for (const PowerEvent event : events)
    {
        const char* const name = Power::powerEventName(event);
        CHECK(name != nullptr);
        CHECK(std::strcmp(name, "UNKNOWN") != 0);
    }
}
}  // namespace

int main()
{
    testChargerManager();
    testBatteryChargeEstimateAndPackWindow();
    testCriticalChargePersistence();
    testTransientAndInvalidSamplesDoNotShutdown();
    testChargingResetsCriticalPersistence();
    testBatteryVoltageFilterDelaysClassification();
    testFsmBasicLifecycle();
    testFsmBatteryAndCancelPaths();
    testStateAndEventTables();

    if (g_failures == 0)
    {
        std::printf("power_monitor host tests: PASS (%d checks)\n", g_checks);
        return 0;
    }
    std::printf("power_monitor host tests: FAIL (%d/%d checks)\n", g_failures, g_checks);
    return 1;
}
