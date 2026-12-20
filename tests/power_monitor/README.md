# PowerMonitor host tests

These tests do not depend on ESP-IDF. They compile only the pure policy parts of
PowerMonitor: charge estimation and critical-low persistence, charger-status
debounce/classification, and state/FSM scheduling.

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror \
  -Icomponents/apps/include \
  -Icomponents/apps/power_monitor \
  components/apps/power_monitor/battery_estimator.cpp \
  components/apps/power_monitor/charger_manager.cpp \
  components/apps/power_monitor/fsm.cpp \
  components/apps/power_monitor/state.cpp \
  tests/power_monitor/power_monitor_test.cpp \
  -o /tmp/power_monitor_test && /tmp/power_monitor_test
```

Coverage:

- pack-voltage window validation; out-of-range/absent battery is `UNKNOWN`, never critical charge;
- filtered pack voltage to estimated charge percentage and hysteresis across `NORMAL/LOW/CRITICAL`;
- automatic shutdown only after critical charge persists continuously for `critical_low_persist_ms`;
- transient dips, invalid samples, recovery and charging reset/withdraw shutdown eligibility;
- charge unknown polarity, active-high/low debounce, short-pulse rejection and read failures;
- complete `BOOT/ACTIVE/SLEEP_PREPARING/SLEEPING/WAKE_PREPARING/SHUTDOWN_PREPARING/OFF` state objects and transitions.
