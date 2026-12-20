# PowerMonitor host tests

这些测试不依赖 ESP-IDF，只编译 `power_monitor` 的纯逻辑部分：充电状态去抖/分类、State 类与 FSM 调度。

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror \
  -Icomponents/apps/include \
  -Icomponents/apps/power_monitor \
  components/apps/power_monitor/charger_manager.cpp \
  components/apps/power_monitor/fsm.cpp \
  components/apps/power_monitor/state.cpp \
  tests/power_monitor/power_monitor_test.cpp \
  -o /tmp/power_monitor_test && /tmp/power_monitor_test
```

覆盖范围：

- 未知充电极性时保持 `UNKNOWN`，不伪造充电状态；
- 低有效/高有效分类、连续样本去抖、短脉冲抑制、读失败保持、状态转换计数；
- `BOOT/ACTIVE/SLEEP_PREPARING/SLEEPING/WAKE_PREPARING/SHUTDOWN_PREPARING/OFF` 全部状态对象；
- 开关机、休眠/唤醒、休眠失败、关机失败、充电中临界电池不关机、未充电临界电池关机；
- 状态表和事件表完整性。
