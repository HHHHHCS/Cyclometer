# power_monitor 组件

`power_monitor` 是应用层电源策略所有者：读取板级充电状态与电池电压，维护去抖/滤波/阈值判断，运行开关机、休眠、唤醒状态机，并由一个工作线程统一调度。它不直接操作 ADC 或 GPIO，只调用 BSP 的 `power.h`；底层引脚与分压配置仍归 BSP。

- 源码：[components/apps/power_monitor](../../../components/apps/power_monitor/)
- 公共接口：[power_monitor.h](../../../components/apps/include/power_monitor/power_monitor.h)
- 充电管理：[charger_manager.cpp](../../../components/apps/power_monitor/charger_manager.cpp)
- 状态机：[fsm.cpp](../../../components/apps/power_monitor/fsm.cpp)、[state.cpp](../../../components/apps/power_monitor/state.cpp)
- 任务编排：[power_monitor.cpp](../../../components/apps/power_monitor/power_monitor.cpp)
- 主机测试：[tests/power_monitor](../../../tests/power_monitor/)

## 架构

```text
BSP power.h
  ├─ powerReadChargeStatus() ─> ChargerManager (极性分类 + N 次去抖)
  └─ powerReadBattery() ──────> VoltageMonitor (滑动平均 + 迟滞 + 临界确认)
                                      │
                 PowerMonitor::Impl 工作线程（唯一状态修改者）
                   ├─ 周期任务：充电 250 ms / 电压 1000 ms / boot 超时 2000 ms
                   ├─ Fsm ─> State 子类：BOOT/ACTIVE/SLEEP_PREPARING/SLEEPING/
                   │                       WAKE_PREPARING/SHUTDOWN_PREPARING/OFF
                   ├─ 状态副作用：timer light sleep / deep sleep
                   └─ Publisher<PowerSnapshot>
```

- `PowerMonitor` 对外是 PImpl 单例（也可用 `PowerConfig` 直接构造）；`instance()` 构造即启动一个工作线程。`isRunning()` 只表示线程存活，不代表电压或充电状态有效；有效性看 `PowerSnapshot` 的 `battery_valid`、`charge_status_valid`。
- 工作线程是 `ChargerManager`、`VoltageMonitor`、`Fsm` 与所有状态字段的唯一修改者。公共 `requestPowerOn/requestPowerOff/requestSleep/requestWake` 只向有界事件队列投递请求，由工作线程取出后交给 FSM；`getLatestStatus()` 和订阅回调拿到的是互斥量保护下的快照。
- 每个采样周期在 `BOOT`/`ACTIVE` 下运行。`BOOT` 在第一次电压采样后（或 boot 超时后）投递 `BOOT_READY`；若此时已确认临界且未充电则直接进入关机准备，否则进入 `ACTIVE`。进入 `ACTIVE` 后，临界电池且未充电会投递 `CRITICAL_BATTERY`。
- `SLEEP_PREPARING` 进入后投递 `SLEEP_READY`；`WAKE_PREPARING` 进入后投递 `WAKE_READY`。真正阻塞的 `esp_light_sleep_start()` / `esp_deep_sleep_start()` 不在 FSM 回调内立即调用，而是等当前事件批次全部处理完再执行；这样已经排在 `SLEEP_READY` 后面的 `WAKE_REQUEST`、或排在关机后的 `POWER_ON_REQUEST` 仍能取消尚未落到硬件的动作。
- 休眠使用 ESP-IDF light sleep，并按 `light_sleep_wake_interval_ms` 配置 timer wake（默认 60 s，0 表示不装 timer wake）；成功返回后投递 `WAKE_REQUEST`。关机使用 deep sleep 并清除全部 wake source；目标板上 `esp_deep_sleep_start()` 不返回，下一次唤醒/复位重新从 `BOOT` 启动，因此目标板上的 `OFF` 不会在本次运行中观测到。`OFF` 和 `SHUTDOWN_READY` 是给逻辑验证、未来非阻塞电源锁存后端保留的状态。

## 充电管理

- `ChargerManager` 是纯逻辑类：输入一次 `read_ok/raw_level/now_ms`，输出 `ChargerSnapshot`。原始电平到 `CHARGING/NOT_CHARGING` 的映射只由 `ChargeActiveLevel` 决定。
- 默认 `charge_status_active_level = UNKNOWN`：硬件充电指示有效电平尚未确认，因此即使引脚能读，也保持 `charge_status_valid=false`、`charge_status=UNKNOWN`，不会猜测正在充电。确认实物有效电平后，在 `power_monitor.cpp` 的 `defaultPowerConfig()` 中设为 `ACTIVE_LOW`/`ACTIVE_HIGH`，或在直接构造 `PowerMonitor` 时传入自定义 `PowerConfig`。
- `charge_debounce_samples` 默认 3；连续相同分类达到阈值才提交新状态，短脉冲会重置候选计数。读失败或非法 raw level 保持最后已确认状态，不推进候选计数；`last_read_ok` 单独记录本次读取结果。

## 电压监测

- 采样值为 BSP 输出的电池包电压 `battery_mv`（mV），不是 ADC 引脚电压。`voltage_filter_samples` 默认 4，使用最近 N 个有效样本的算术平均；读失败/`battery_valid=0` 会清空滤波窗口并把对外 `battery_level` 置为 `UNKNOWN`，但保留内部已确认等级用于恢复迟滞。
- 默认单节锂电阈值：`CRITICAL <= 3300 mV`、`LOW <= 3500 mV`、`CRITICAL` 恢复到 `>=3400 mV` 降为 `LOW`、`LOW` 恢复到 `>=3600 mV` 回到 `NORMAL`。所有阈值可通过 `PowerConfig` 调整；非法阈值组合整体回退默认值并告警。
- `CRITICAL` 需要连续 `critical_confirm_samples`（默认 3）个滤波后样本不高于临界阈值，避免单次 ADC 噪声触发关机；`LOW` 和恢复判断按上述阈值立即生效。充电中只报告电压等级，不触发临界关机。

## 状态机

`Fsm` 持有当前 `State*`；具体状态类继承 `State` 并实现 `onEvent()`，只调用 `StateContext::requestTransition()`，不访问硬件。`Fsm` 在当前状态处理函数返回后才应用待处理转换，转换时调用旧状态的 `onExit()` 与新状态的 `onEnter()`。

| 当前状态 | 事件 | 目标状态 |
| --- | --- | --- |
| `BOOT` | `BOOT_READY` 且临界未充电 | `SHUTDOWN_PREPARING` |
| `BOOT` | `BOOT_READY` 其他情况 | `ACTIVE` |
| `BOOT` | `POWER_OFF_REQUEST` | `SHUTDOWN_PREPARING` |
| `ACTIVE` | `SLEEP_REQUEST` | `SLEEP_PREPARING` |
| `ACTIVE` | `POWER_OFF_REQUEST` / 临界未充电的 `CRITICAL_BATTERY` | `SHUTDOWN_PREPARING` |
| `SLEEP_PREPARING` | `SLEEP_READY` | `SLEEPING` |
| `SLEEP_PREPARING` | `SLEEP_FAILED` / `WAKE_REQUEST` | `WAKE_PREPARING` |
| `SLEEPING` | `WAKE_REQUEST` / `SLEEP_FAILED` | `WAKE_PREPARING` |
| `WAKE_PREPARING` | `WAKE_READY` | `ACTIVE` |
| `SHUTDOWN_PREPARING` | `SHUTDOWN_READY` | `OFF` |
| `SHUTDOWN_PREPARING` | `SHUTDOWN_FAILED` / `POWER_ON_REQUEST` | `ACTIVE` |
| `OFF` | `POWER_ON_REQUEST` | `BOOT` |

所有未列出的组合都保持当前状态。`SLEEP_PREPARING`、`SLEEPING`、`WAKE_PREPARING` 收到 `POWER_OFF_REQUEST`，以及这些状态在未充电时收到临界电池事件，也会进入 `SHUTDOWN_PREPARING`。状态进入时间、转换计数与电源快照一起发布。

## 使用说明

```cpp
auto &power = Power::PowerMonitor::instance();
const auto id = power.subscribe([](const Power::PowerSnapshot &s) {
    // s.state / s.battery_level / s.battery_mv / s.charge_status
});
if (auto latest = power.getLatestStatus(); latest) { /* 使用副本 */ }

power.requestSleep();
power.requestWake();
power.requestPowerOff();
power.requestPowerOn();
power.unsubscribe(id);
```

- 订阅回调在工作线程中执行，必须短小，不得阻塞或调用显示传输；`unsubscribe()` 不等待已经在途的回调。
- `requestWake()` 不能打断已经进入的 CPU light sleep；必须由已配置的硬件唤醒源（当前默认 timer wake）先让 `esp_light_sleep_start()` 返回，工作线程才会处理唤醒请求。
- 进入 deep sleep 前不会调用其他 app 模块的 stop/flush 钩子；需要持久化的模块仍按各自节奏落盘。`powerDeinit()` 仍由 BSP 生命周期负责，本组件不重复释放 BSP 电源设备。
- `PowerConfig` 的充电极性默认为 `UNKNOWN`；产品集成必须按实物确认后设置，否则充电状态不可用，但电压监测与状态机仍可运行。

## 开发方法

1. 纯策略（充电去抖、状态转换）优先在 `charger_manager`、`state`、`fsm` 中修改，并运行 `tests/power_monitor` 主机测试。
2. 采样周期、阈值或编排顺序变化同步更新本文件与测试；不要在 HMI 或 `main` 复制状态机。
3. 修改后执行 `idf.py build`，并用 `tests/power_monitor/README.md` 的 `g++` 命令运行主机测试。

## 禁止行为

- 禁止在充电有效电平未确认时伪造 `CHARGING/NOT_CHARGING`；禁止在 ADC 读数无效时发布有效电压或有效电池等级。
- 禁止在 `main`、HMI 或回调中直接修改电源状态；所有转换必须经 `PowerMonitor` 事件队列与 FSM。
- 禁止绕过 `ChargerManager`/`VoltageMonitor` 直接把原始 ADC/GPIO 值写入状态机；禁止在 `State` 子类中访问硬件或阻塞。
- 禁止在持锁时调用订阅回调；禁止把 `isRunning()` 当作电池或充电状态有效的依据。
- 禁止在未评估唤醒源与功耗影响的情况下启用 deep sleep 之外的电源锁存，或把 `esp_deep_sleep_start()` 改成会立即返回的伪关机。
