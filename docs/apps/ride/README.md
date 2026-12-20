# ride 组件

`ride` 通过 `Ride::OdoTripService` 从导航状态累计总里程 ODO、单次里程 TRIP 和移动时间，并把 ODO/TRIP 以毫米整数持久化到 NVS。它不读取传感器，也不直接驱动显示。

- 源码：[components/apps/ride](../../../components/apps/ride/)
- 公共接口：[odo_trip_service.h](../../../components/apps/include/ride/odo_trip_service.h)
- 实现：[odo_trip_service.cpp](../../../components/apps/ride/odo_trip_service.cpp)
- 头文件导航：[include/ride](../include/ride/)

## 架构

```text
NavigationStateService ──(subscribe)──> OdoTripService.Impl
                                           │ onNavigationState()
                                           ├─ 移动时间积分（steady_clock）
                                           ├─ 2D Haversine 距离累计（GNSS 位置）
                                           ├─ Publisher<RideMetrics>
                                           └─ NVS: namespace=ride, odo_mm/trip_mm (u64 毫米)
```

- 单例构造时读取 NVS 的 `ride/odo_mm`、`ride/trip_mm`，随后订阅 `NavigationStateService`；订阅成功即 `isRunning()==true`。析构时再持久化一次并取消订阅。
- 每次导航状态到达：先更新移动时间（`state.moving` 的上升沿开始计时、下降沿累加并停止）；然后按门控累计距离；构建 `RideMetrics` 并发布。`moving_time_seconds` 是“已累计 + 当前移动段”的值。
- 距离门控：`position_valid` 必须为真；`hdop_valid && hdop > 4.5` 时跳过；`position_timestamp` 必须严格递增；首个有效点只设锚点；之后用 Haversine（地球半径 6,371,000 m）计算；距离小于 `1.2 m` 不计；大于 `max(80 m, dt×25 m/s)` 视为跳变并拒绝。
- 接受距离时同时累加 `odometer_m_` 与 `trip_m_`。持久化在导航回调线程中同步执行：距上次 ≥60 s，或 ODO/TRIP 任一相对上次保存变化 ≥120 m 时触发；两键都写成功才更新保存快照并把 `persistence_ready` 置真。
- `RideMetrics` 包含时间戳、`odometer_km`、`trip_km`、`moving_time_seconds`、`moving`、`persistence_ready`。所有累计状态在 `mutex_` 内更新，发布在锁外执行。

## 子组件文档

本目录没有独立子目录子组件。唯一实现是 `OdoTripService`，依赖的 `Publisher<T>` 见 [utilities/README.md](../utilities/README.md)，输入契约见 [navigation/README.md](../navigation/README.md)。

## 基线规则

- ODO/TRIP 只能由 `NavigationState` 的 GNSS 位置与移动状态累计；不得在此组件引入 IMU 航位推算、速度积分或读取硬件。
- 必须保留 `position_valid`、HDOP、时间戳递增、最小距离和跳变门控；无效定位、低质量定位和跳变不得增加里程，也不得改写 `position_valid`。
- ODO 与 TRIP 是不同量：`resetTrip()` 只清 TRIP 和移动时间，不清 ODO；不要私自重置 ODO。
- 持久化单位和键名是基线：NVS namespace `ride`，`odo_mm`/`trip_mm` 为 u64 毫米。距离输出换算为 km；不得改成浮点米存储或新键而不做迁移设计。
- `moving_time_seconds` 只在本次运行期累计，不持久化；`persistence_ready` 只表示至少有一次读取或写入成功，不保证两键始终一致。当前写失败不打印错误，不要把它当作已可靠落盘。
- 回调来自导航发布线程；锁内不发布、不阻塞，持久化在当前实现中是同步的，修改前要考虑对导航发布线程的影响。
- `getLatestMetrics()` 在首次导航状态到达前为空；`isRunning()` 只表示已成功订阅，不代表有里程数据。

## 使用说明

`Ride::OdoTripService::instance()` 构造即加载并开始订阅；建议在 `NavigationStateService::instance()` 之后创建。`main` 会检查 `isRunning()`，但失败不会阻止其他应用启动。

```cpp
auto &ride = Ride::OdoTripService::instance();
auto id = ride.subscribe([](const Ride::RideMetrics &m) {
    // m.odometer_km / m.trip_km / m.moving_time_seconds / m.persistence_ready
});
if (auto latest = ride.getLatestMetrics(); latest) { /* 使用副本 */ }
ride.resetTrip(); // 只清 TRIP 与移动时间，随后持久化并发布
ride.unsubscribe(id);
```

- `resetTrip()` 同步把 TRIP 和移动时间清零，立即调用 `persistMetrics()`，并发布新的 `RideMetrics`；它不会改变 ODO。
- 订阅回调在导航状态发布线程执行，必须短小；`unsubscribe()` 不等待已在途回调。
- 当前实现每个导航状态都调用 `publish()`（可能来自 GNSS 或 IMU 更新）；订阅方应能承受高频重复值。

## 开发方法

### 既定架构

`ride` 是导航状态的下游消费者和里程唯一所有者：距离/计时计算、NVS 持久化与 `RideMetrics` 发布都在 `OdoTripService` 内。HMI 只订阅 `RideMetrics`，不参与里程计算。

### 设计路线

1. 先在 `RideMetrics`/`NavigationState` 契约中写明新增字段、单位、有效性和默认值，并判断是否需要迁移 NVS 旧值。
2. 纯计算优先抽出小函数并用固定输入验证：Haversine 距离、最小距离、HDOP 门控、时间戳重复/倒退、跳变拒绝、TRIP 重置与移动时间边界。
3. 在 `OdoTripService::Impl` 中保持锁顺序（`mutex_` 内更新，锁外发布/持久化），不要在回调线程新增阻塞或 UI 调用。
4. 运行 `idf.py build` 和可用的主机/板级验证；同步更新本 README、公开头文件导航与 `WORKLOG.md`。若改变持久化格式，必须同时写迁移/兼容方案。

## 禁止行为

- 禁止从 IMU、气压计或其他传感器自行积分里程；禁止绕开 `NavigationStateService` 直接订阅 `GNSSMonitor`。
- 禁止把 `resetTrip()` 实现为清零 ODO，禁止在没有新定位时累计距离，禁止放宽 `position_valid`/HDOP/时间戳/跳变门控以追求更大的里程。
- 禁止在每次导航更新都写 NVS，禁止把移动时间当成已持久化，禁止把 `persistence_ready` 当作两个键都已保存的保证。
- 禁止在持锁时发布 `RideMetrics`、调用外部回调或做长耗时 I/O；禁止在回调中直接更新 UI。
- 禁止未经迁移就更改 `ride` 命名空间、键名、毫米单位或 `RideMetrics` 字段含义；禁止把里程计算的失败静默转换成有效值。
