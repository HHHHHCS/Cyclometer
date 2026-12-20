# location 组件

`location` 负责从 GNSS 设备读取 NMEA 字节流、校验和解析，并把完整的定位/运动快照发布为 `Location::GNSSData`。它不判断导航状态，也不向 HMI 提供数据。

- 源码：[components/apps/location](../../../components/apps/location/)
- 公共接口：[gnss_monitor.h](../../../components/apps/include/location/gnss_monitor.h)
- 组件内部数据/解析契约：[gnss_data_parser.h](../../../components/apps/location/include/gnss_data_parser.h)、[nmea_data_def.h](../../../components/apps/location/include/nmea_data_def.h)
- 头文件导航：[location/include](include/)

## 架构

`GNSSMonitor` 的单例构造会为 `GNSS_DEV_0` 创建一个 `GNSSDevWorker` 并启动两个线程：

```text
BSP gnss_dev_read_noblock() ─> readerLoop（逐字节，raw_nmea_ 加锁）
                                      │ condition_variable
                                      ▼
                              parserLoop ─> NMEAParser.parse()/takeData()
                                      │ 完整 GNSSData
                                      ▼
                                Publisher<GNSSData> ─> NavigationStateService 等订阅方
```

- `readerLoop` 每次读取一个字节，读到换行时累计语句数；无数据时休眠 2 ms。原始缓冲上限 2048 字节，超出时从最后一个 `$` 截断到该起点，防止无限增长。
- `parserLoop` 在条件变量上等待完整 `$...\n` 语句或 2 s 超时；取出语句后交给该 worker 独占的 `NMEAParser`，并负责 2 s 周期的状态诊断日志。
- `NMEAParser::parse()` 先做 XOR 校验和；识别 `RMC/GGA/GSA/GSV/VTG` 语句类型和 `GP/GL/GA/BD/GB/PQ/QZ/GN` talker。未知 talker 或未知语句返回 `false`。
- 解析结果按 talker class 分槽保存。RMC 提供位置/UTC/时间戳（只有状态 `A` 才把位置标为更新），VTG 提供速度和真航迹，GGA 提供海拔与 fix 质量，GSA 提供 fix 类型与 DOP。同一 class 同时收到有效位置与运动后，`takeData()` 才返回一次合并快照并清除完成位；不同 talker class 不拼接。
- `GNSSData` 的字段包括系统时间戳、经纬度、海拔、真航迹、速度、DOP、UTC 时分秒/有效位、fix 类型和完成位。它不携带最新值缓存，`GNSSMonitor` 只提供订阅接口。

## 子组件文档

本目录没有独立子目录子组件。`NMEAParser`/`GNSSData` 是 `location` 内部实现，接口见 [location/include/README.md](include/README.md) 与源码链接；上层消费契约见 [navigation/README.md](../navigation/README.md)。

## 基线规则

- GNSS 读取与解析只在本组件内；`GNSSMonitor` 是 `GNSS_DEV_0` 的唯一所有者。固定 UART 配置由 BSP 的 GNSS 配置提供，应用层不得动态探测或覆盖引脚。
- 校验和失败的语句必须丢弃；未知 talker、未知语句或字段不足的语句不得发布。不要为了“有数据”而关闭校验。
- `GNSSData::completed` 只在 `takeData()` 的返回快照中为 `true`；一次发布要求同一 talker class 同时具备 RMC 位置更新和 VTG 运动更新。没有超时窗口，也不跨 class 合并。
- 位置来源为 RMC 经纬度；GGA 的 fix 质量到 fix 类型的映射是“非 INVALID 即 FIX_3D”，随后 GSA 可能覆盖 `fix_type`。`dop` 顺序为 PDOP/HDOP/VDOP；UTC 只从 RMC 取。
- `isReady()` 只表示设备初始化和工作线程已启动，不代表已收到语句或已定位。没有 fix 时 `fix_type` 可为 `NO_FIX`/`UNKNOWN`，必须保留真实值。
- 回调在 parser 线程上同步执行；订阅回调不得阻塞或做重活。`unsubscribe()` 不等待已经在途的回调。`getLatestData()` 不是本组件的 API，不要假设存在最新快照。
- 读失败/无数据诊断应节流：当前无数据告警前 3 条为 2 s 周期，之后 30 s 重复；不要恢复逐句 INFO 或临时逐字节日志。

## 使用说明

`Location::GNSSMonitor::instance()` 构造即启动设备与线程，没有公共 `start()`/`stop()`。

```cpp
auto &gnss = Location::GNSSMonitor::instance();
const auto id = gnss.subscribe([](const Location::GNSSData &data) {
    if (data.fix_type == Location::NMEA::FixType::FIX_3D) {
        // data.latitude / longitude / altitude_m / speed_kph / true_track ...
    }
});
if (!gnss.isReady()) {
    // GNSS 设备/线程启动失败；仍可继续运行其他应用
}
gnss.unsubscribe(id);
```

- `subscribe()` 返回非零 id；传入空回调返回 `kInvalidSubscriptionId`。`unsubscribe()` 返回是否实际移除。
- 回调在 GNSS parser 线程中执行；不要直接操作 UI 或做文件 I/O。需要跨组件使用时应通过 `NavigationStateService`。
- `GNSSData` 是组件内部契约，位于 `location/include`；外部组件不要直接包含该私有头，优先消费 `NavigationState`。
- 状态日志：每 2 s 打印语句数/解析数/卫星数；超过 5 s 未得到 2D/3D fix 时打印无 fix 行，不把旧坐标伪装成当前定位。

## 开发方法

### 既定架构

设备读取与 NMEA 解析属于 `location`，导航融合属于 `navigation`，HMI 不直接接触 GNSS。单设备 worker 的 reader/parser 两线程模型、每 class 独立解析槽和 `Publisher<GNSSData>` 发布是既定结构。

### 设计路线

1. 先确定新增/修改字段的 NMEA 来源、单位、有效性和默认值；优先扩展 `GNSSData` 与解析器内部结构，不改动上层消费语义。
2. 在 `NMEAParser` 中实现解析与校验，并用有代表性的有效/坏校验和/缺字段/多 talker 语句做验证；保持 `parse()` 与 `takeData()` 的完成语义。
3. 需要新的线程/设备行为时留在 `GNSSDevWorker`；不要引入阻塞读。将状态/错误通过诊断和 `GNSSData` 的明确字段表达。
4. 运行 `idf.py build`，并在可用的串口日志上确认数据路径；同步更新本 README、私有头文件导航和 `WORKLOG.md`。

## 禁止行为

- 禁止在 HMI、`navigation` 或 `main` 中直接调用 `gnss_dev_*`、读取串口或解析 NMEA；禁止绕过 `GNSSMonitor` 另建 GNSS 读取线程。
- 禁止跳过校验和、跨 talker 拼接、把未同时具备位置与运动的半成品发布为 `GNSSData`，或把 `NO_FIX`/`UNKNOWN` 改写为有效定位。
- 禁止把 `isReady()` 当作定位有效，禁止在无 fix 时发布旧坐标并声称当前有效。
- 禁止在订阅回调里阻塞、长时间持锁或调用 LVGL/文件系统；禁止让 `unsubscribe()` 后仍依赖旧回调的裸指针生命周期。
- 禁止恢复已删除的 GNSS 引脚/波特率自动探测和动态覆盖路径；禁止改固定 UART 配置或把日志级别临时调到逐字节调试。
