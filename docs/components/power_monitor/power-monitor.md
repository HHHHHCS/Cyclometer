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
  └─ powerReadBattery() ──────> BatteryEstimator (滑动平均 + 电量估算 + 低电量持续时间)
                                      │
                 PowerMonitor::Impl 工作线程（唯一状态修改者）
                   ├─ 周期任务：充电 250 ms / 电压 1000 ms / boot 超时 2000 ms
                   ├─ Fsm ─> State 子类：BOOT/ACTIVE/SLEEP_PREPARING/SLEEPING/
                   │                       WAKE_PREPARING/SHUTDOWN_PREPARING/OFF
                   ├─ 状态副作用：timer light sleep / deep sleep
                   └─ Publisher<PowerSnapshot>
```

- `PowerMonitor` 对外是 PImpl 单例（也可用 `PowerConfig` 直接构造）；`instance()` 构造即启动一个工作线程。`isRunning()` 只表示线程存活，不代表电压或充电状态有效；有效性看 `PowerSnapshot` 的 `battery_valid`、`charge_status_valid`。
- `PowerMonitor` 工作线程在创建前用 `esp_pthread_set_cfg()` 单独配置 8192 字节栈，线程名为 `power_monitor`；不修改全局 `CONFIG_PTHREAD_TASK_STACK_SIZE_DEFAULT`。若该 per-thread 配置失败，`isRunning()` 保持 false 并由调用方告警，不会退回小栈运行。
- 工作线程是 `ChargerManager`、`BatteryEstimator`、`Fsm` 与所有状态字段的唯一修改者。公共 `requestPowerOn/requestPowerOff/requestSleep/requestWake` 只向有界事件队列投递请求，由工作线程取出后交给 FSM；`getLatestStatus()` 和订阅回调拿到的是互斥量保护下的快照。
- 每个采样周期在 `BOOT`/`ACTIVE` 下运行。`BOOT` 在第一次电压采样后（或 boot 超时后）投递 `BOOT_READY` 并进入 `ACTIVE`；单次低电压不会使刚启动的板子直接关机。进入 `ACTIVE` 后，只有**临界低电量连续持续时间达到 `critical_low_persist_ms` 且未充电**，`BatteryEstimator` 才把 `auto_shutdown_eligible` 置真，随后投递 `CRITICAL_BATTERY` 进入关机准备。
- `SLEEP_PREPARING` 进入后投递 `SLEEP_READY`；`WAKE_PREPARING` 进入后投递 `WAKE_READY`。真正阻塞的 `esp_light_sleep_start()` / `esp_deep_sleep_start()` 不在 FSM 回调内立即调用，而是等当前事件批次全部处理完再执行；这样已经排在 `SLEEP_READY` 后面的 `WAKE_REQUEST`、或排在关机后的 `POWER_ON_REQUEST` 仍能取消尚未落到硬件的动作。
- 休眠使用 ESP-IDF light sleep，并按 `light_sleep_wake_interval_ms` 配置 timer wake（默认 60 s，0 表示不装 timer wake）；成功返回后投递 `WAKE_REQUEST`。关机使用 deep sleep 并清除全部 wake source；目标板上 `esp_deep_sleep_start()` 不返回，下一次唤醒/复位重新从 `BOOT` 启动，因此目标板上的 `OFF` 不会在本次运行中观测到。`OFF` 和 `SHUTDOWN_READY` 是给逻辑验证、未来非阻塞电源锁存后端保留的状态。

## 充电管理

- `ChargerManager` 是纯逻辑类：输入一次 `read_ok/raw_level/now_ms`，输出 `ChargerSnapshot`。原始电平到 `CHARGING/NOT_CHARGING` 的映射只由 `ChargeActiveLevel` 决定。
- 默认 `charge_status_active_level = UNKNOWN`：硬件充电指示有效电平尚未确认，因此即使引脚能读，也保持 `charge_status_valid=false`、`charge_status=UNKNOWN`，不会猜测正在充电。确认实物有效电平后，在 `power_monitor.cpp` 的 `defaultPowerConfig()` 中设为 `ACTIVE_LOW`/`ACTIVE_HIGH`，或在直接构造 `PowerMonitor` 时传入自定义 `PowerConfig`。
- `charge_debounce_samples` 默认 3；连续相同分类达到阈值才提交新状态，短脉冲会重置候选计数。读失败或非法 raw level 保持最后已确认状态，不推进候选计数；`last_read_ok` 单独记录本次读取结果。

## 电量估算与低电量关机

- 采样值为 BSP 输出的电池包电压 `battery_mv`（mV），不是 ADC 引脚电压。`voltage_filter_samples` 默认 4，使用最近 N 个有效样本的算术平均；读失败、`battery_valid=0` 或电压落在有效单节电池窗口之外（默认 `2500..4500 mV`）时，清空滤波窗口和持续时间计时，对外 `battery_valid=false`、`battery_percent=-1`、`battery_level=UNKNOWN`。低于有效窗口表示未接电池/采样异常，**不表示 0% 电量，更不会触发自动关机**；如果供电真的瞬间塌陷，MCU 会自行掉电/复位。
- `BatteryEstimator` 用单节锂电典型 OCV 曲线把滤波后电压换算成 0..100% 的近似电量 `battery_percent`。等级默认按电量划分：`CRITICAL <=5%`、`LOW <=20%`；`CRITICAL` 恢复到 `>=10%` 降为 `LOW`，`LOW` 恢复到 `>=25%` 回到 `NORMAL`。百分比和恢复阈值均可通过 `PowerConfig` 调整，非法组合回退默认值并告警。
- 电源策略以**电量及其持续时间**为准，不做电压猛掉/`dV/dt` 检测：任何一次低电压只影响当前电量分类，`auto_shutdown_eligible` 只在 `level==CRITICAL` 连续保持 `critical_low_persist_ms`（默认 60000 ms，允许范围 1000..600000 ms）且未充电时才成立。期间电压恢复、读数无效/超出电池窗口、或检测到充电都会清零 `critical_low_elapsed_ms` 并撤回关机资格；真正关机前还会有充电状态检查。`PowerSnapshot.battery_level` 可立即显示 `CRITICAL` 供 UI 提示，但 FSM 使用的是持久化后的 `auto_shutdown_eligible`。
- 运行日志会报告电量估算与持久化过程：`Battery detected: charge=..% ...`、`Battery level -> ...`、`Critical low charge persisted ... auto-shutdown eligible.` 或 `Battery unavailable/out of pack range ... auto-shutdown inhibited.`。

## 状态机

`Fsm` 持有当前 `State*`；具体状态类继承 `State` 并实现 `onEvent()`，只调用 `StateContext::requestTransition()`，不访问硬件。`Fsm` 在当前状态处理函数返回后才应用待处理转换，转换时调用旧状态的 `onExit()` 与新状态的 `onEnter()`。

| 当前状态 | 事件 | 目标状态 |
| --- | --- | --- |
| `BOOT` | `BOOT_READY` 且临界低电量已持久化未充电 | `SHUTDOWN_PREPARING` |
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
- `PowerConfig` 的充电极性默认为 `UNKNOWN`；产品集成必须按实物确认后设置，否则充电状态不可用，但电量估算与状态机仍可运行（此时低电量持久化不会被充电状态暂停）。

## 开发方法

1. 纯策略（电量估算/持久化、充电去抖、状态转换）优先在 `battery_estimator`、`charger_manager`、`state`、`fsm` 中修改，并运行 `tests/power_monitor` 主机测试。
2. 采样周期、阈值或编排顺序变化同步更新本文件与测试；不要在 HMI 或 `main` 复制状态机。
3. 修改后执行 `idf.py build`，并用 `tests/power_monitor/README.md` 的 `g++` 命令运行主机测试。

## 禁止行为

- 禁止在充电有效电平未确认时伪造 `CHARGING/NOT_CHARGING`；禁止在 ADC 读数无效时发布有效电压或有效电池等级。
- 禁止在 `main`、HMI 或回调中直接修改电源状态；所有转换必须经 `PowerMonitor` 事件队列与 FSM。
- 禁止绕过 `ChargerManager`/`BatteryEstimator` 直接把原始 ADC/GPIO 值写入状态机；禁止在 `State` 子类中访问硬件或阻塞；禁止用单次电压越限或电压变化率直接触发自动关机。
- 禁止在持锁时调用订阅回调；禁止把 `isRunning()` 当作电池或充电状态有效的依据。
- 禁止在未评估唤醒源与功耗影响的情况下启用 deep sleep 之外的电源锁存，或把 `esp_deep_sleep_start()` 改成会立即返回的伪关机。
