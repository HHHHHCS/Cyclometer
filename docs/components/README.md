# apps 组件与文档导航

`components/apps` 是 `h_cyclometer` 的应用层，使用 C++17，承载传感器采集编排、姿态估计、导航状态发布、骑行里程、离线地图和 HMI。它只通过 BSP 与平台适配层的公共接口访问硬件和系统能力；顶层由 `main` 完成板级初始化并创建各单例。

本文是 apps 组件总览和各一级组件目录的导航；`docs/components/<组件>/` 中的具名文档分别描述该组件及其子组件。

- 源码：[components/apps](../../components/apps/)
- 构建入口：[CMakeLists.txt](../../components/apps/CMakeLists.txt)、[idf_component.yml](../../components/apps/idf_component.yml)
- 公共头文件：[components/apps/include](../../components/apps/include/)

## 架构

分层为 `main -> apps -> bsp`，`platform_abstraction` 提供日志、时间等横切适配。`main` 先完成板级与存储初始化，再创建应用单例；单例在构造时自行启动，`main` 只读取状态并进入 supervisor，不承担业务数据搬运。

```text
GNSSMonitor ──┐
              ├─> NavigationStateService ──┬─> UiProxy ─> LvglUi ─> ScreenDriver ─> BSP display
ImuMonitor ───┘                           └─> OdoTripService ─> BSP storage(NVS)
HmiMonitor ── 编排 ScreenDriver / InputDriver / BacklightManager / UiProxy
UiProxy ──> OfflineMapService.evaluateViewport()（地图文件只在该服务内访问）
```

- `attitude`：IMU/MAG 采样与姿态 EKF；不含惯导。
- `location`：GNSS 串口读取、NMEA 解析和发布。
- `navigation`：融合为 `NavigationState`，并提供离线地图包发现与视口查询。
- `ride`：由导航状态累计 ODO/TRIP、移动时间并持久化。
- `power_monitor`：充电状态管理、电池电压监测与开关机/休眠/唤醒状态机。
- `hmi`：显示、输入、背光、UI 状态和渲染；只通过 `UiProxy` 订阅业务数据。
- `utilities`：头文件模板 `Publisher<T>`；`video` 当前为空占位，不参与构建。

参与编译的目录为 `location`、`attitude`、`attitude/ekf`、`navigation`、`ride`、`power_monitor`、`hmi`、`hmi/screen`、`hmi/input`、`hmi/backlight`、`hmi/ui_proxy`、`hmi/ui/lvgl`。构建依赖为 `platform_abstraction`、`bsp`、`lvgl`、`pthread`。

## 子组件文档

| 组件 | 文档 | 职责 |
| --- | --- | --- |
| attitude | [attitude.md](attitude/attitude.md) | IMU/MAG 采集与姿态 EKF |
| location | [location.md](location/location.md) | GNSS 读取与 NMEA 解析 |
| navigation | [navigation.md](navigation/navigation.md) | 导航状态融合与离线地图服务 |
| ride | [ride.md](ride/ride.md) | ODO/TRIP 累计、计时与持久化 |
| power_monitor | [power-monitor.md](power_monitor/power-monitor.md) | 充电管理、电压监测与电源状态机 |
| hmi | [hmi.md](hmi/hmi.md) | 显示、输入、背光、UI 与调度 |
| utilities | [utilities.md](utilities/utilities.md) | `Publisher<T>` 头文件工具 |
| video | [video.md](video/video.md) | 空占位目录，当前无实现 |

## 基线规则

- 保持 `main -> apps -> bsp` 的分层与依赖方向：`apps` 可以使用 BSP 的公共接口，BSP 不得反向依赖 `apps`；应用私有实现不放进公共头文件。
- 采用 C++17 与 PImpl/不透明句柄隐藏私有细节；公共接口位于 `components/apps/include`，模块内部头文件保持在各自目录。
- 单一所有者是现有架构的硬边界：设备 I/O 只在对应 monitor/driver；公开航向只由 `NavigationStateService` 基于 GNSS 真航迹产生；离线地图的文件名、路径和解析只在 `OfflineMapService` 内；显示与输入只在 `hmi/screen`、`hmi/input`。
- 单例构造即启动。`isReady()`/`isRunning()` 只表示初始化或线程/订阅状态，不表示 GNSS 已有定位、IMU 姿态有效或地图包已就绪；有效性必须读对应的 `valid`、`fix_type`、`package_status` 等字段。
- 跨线程共享状态必须用互斥量或原子量保护；发布器在锁内复制订阅者、在锁外调用回调，因此订阅回调应短小且不得阻塞。`unsubscribe()` 不等待已经在途的回调，订阅方负责生命周期。
- 保留现有单位与约定：速度 `km/h`、距离 `km`、海拔 `m`、温度 `℃`、气压 `Pa`、航向为相对磁北或真北的顺时针角度时必须在字段/契约中说明；不得在调用方私自换轴或换单位。
- 不在回调线程里执行长文件 I/O、等待锁或大批量渲染。日志优先通过 SDK 配置控制，不用临时改日志级别作为常规诊断手段。
- `attitude/ekf/attitude_ekf.cpp` 必须继续使用 `-fno-fast-math` 编译，以保留 `std::isfinite` 和 NaN 传播门控。

## 使用说明

在 `main` 中按依赖顺序创建单例即可，无需调用 `start()`：

```cpp
auto &gnss = Location::GNSSMonitor::instance();
auto &imu = Attitude::ImuMonitor::instance();
auto &nav = Navigation::NavigationStateService::instance();
auto &ride = Ride::OdoTripService::instance();
auto &power = Power::PowerMonitor::instance();
auto &map = Navigation::OfflineMapService::instance();
auto &hmi = Hmi::HmiMonitor::instance();
```

- `GNSSMonitor::isReady()` 表示 GNSS 设备与工作线程已启动；是否有定位看 `GNSSData::fix_type` 和位置字段。
- `ImuMonitor::isRunning()` 表示采样线程运行中；姿态是否可用看 `ImuData::attitude_valid`，航向是否以磁北为参考看 `heading_referenced`。
- `OfflineMapService::isRunning()` 只表示存储基路径已解析；包状态通过 `getPackageStatus()` 查询。
- 数据订阅使用各服务的 `subscribe()`/`unsubscribe()`；需要最新快照时使用 `ImuMonitor::getLatestData()`、`NavigationStateService::getLatestState()`、`OdoTripService::getLatestMetrics()`。`GNSSMonitor` 当前不提供最新快照缓存，只能订阅。
- 完整启动路径见 [main.cpp](../../main/main.cpp)；构建在 ESP-IDF 环境中于工程根目录执行 `idf.py build`。

## 开发方法

### 既定架构

当前分层、单例生命周期、服务间发布/订阅关系以及“谁拥有设备与状态”的边界是既定架构。新需求先判断应由现有哪个组件负责，在其内部扩展；不要把新状态藏到 `main`、HMI 或回调 lambda 中，也不要绕过 `NavigationStateService` 或 `OfflineMapService` 直连底层。

### 设计路线

1. 先写清需求的数据契约：字段含义、单位、坐标系、有效性、状态码、更新频率和失败语义。
2. 定位唯一所有者：采集归 monitor，融合归 `navigation`，里程归 `ride`，显示/输入归 `hmi`，地图包归 `OfflineMapService`。跨组件只经公共接口或 `Publisher<T>`。
3. 以最小纵向切片实现：先改接口与文档，再改实现与接线；新子组件要同时在 `CMakeLists.txt` 注册源码/私有头路径，并新增同名文档目录。
4. 补充验证：优先为纯逻辑（EKF、解析器、里程计算）加主机测试，再做 `idf.py build` 与必要的板级/串口验证；最后更新组件文档、契约文档和 `WORKLOG.md`。

## 禁止行为

- 禁止 `main`、`hmi` 或 UI 直接读传感器、写 NVS、打开地图文件或解析 `MANIFEST.JSN`/`TILES.BIN`；禁止 BSP 依赖 `apps`。
- 禁止绕过 `Publisher<T>` 新建一套不受生命周期管理的全局回调表，或在回调中阻塞、长时间持锁、调用 LVGL/显示传输。
- 禁止把 `ImuMonitor` 的磁航向/姿态 yaw 提升为公开真北航向，禁止在 `ImuMonitor` 内恢复 GNSS 订阅、互补滤波、在线磁校准或惯导；INS 属于 `navigation` 的设计范围，当前未实现。
- 禁止在字段无效时伪造 `position_valid`、`heading_valid`、`attitude_valid`、`heading_referenced` 或把 `isRunning()` 当成数据有效。
- 禁止未经契约变更就改包路径、状态枚举、坐标系、单位、距离阈值或持久化键；禁止把离线地图契约重新泄漏给 HMI。
- 禁止把 `video` 当作已有能力，或恢复已删除的 GNSS 探测/引脚覆盖路径；禁止将 `attitude_ekf.cpp` 改成快速数学编译。
