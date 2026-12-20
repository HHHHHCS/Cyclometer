# navigation 组件

`navigation` 包含两个面向不同问题的服务：`NavigationStateService` 把 GNSS 与 IMU 的最近值融合为统一的 `NavigationState`；`OfflineMapService` 负责余杭试点离线地图包发现、校验和视口道路叠层查询。它不拥有传感器或屏幕。

- 源码：[components/apps/navigation](../../../components/apps/navigation/)
- 公开接口：[navigation_state_service.h](../../../components/apps/include/navigation/navigation_state_service.h)、[offline_map_service.h](../../../components/apps/include/navigation/offline_map_service.h)
- 离线地图包契约：[MAP-1-yuhang-package-contract.md](MAP-1-yuhang-package-contract.md)
- 头文件导航：[include/navigation](../include/navigation/)

## 架构

```text
GNSSMonitor.GNSSData ─┐
                      ├─> NavigationStateService ─> Publisher<NavigationState> ─> UiProxy / OdoTripService
ImuMonitor.ImuData ───┘
                                                       NavigationStateService（只做状态映射，不做 INS）

UiProxy.fetchMapOverlay ─> OfflineMapService.evaluateViewport() ─> BSP storage + /YHMAP 文件
```

### NavigationStateService

- 单例构造时订阅 `Location::GNSSMonitor` 与 `Attitude::ImuMonitor`，任一上游发布都会在互斥量内更新最近值、重新构建 `NavigationState`，复制快照后释放锁再发布。两个订阅任一失败则 `isRunning()` 为 `false`。
- GNSS 字段映射：位置、速度、海拔、fix 类型、HDOP（`dop[1] > 0` 时有效）、UTC+8 的本地时分（仅当 UTC 有效）、`moving` 和 `heading`。
- `position_valid` 当且仅当 `fix_type != NO_FIX`、经纬度有限且不同时接近 `(0,0)`（绝对值小于 `1e-6`）。`moving` 只由 GNSS 速度有限且 `>=1.5 km/h` 得到。
- `heading_valid` 只在位置有效、`moving` 且 GNSS `true_track` 有限时成立，并把真航迹归一化到 `[0,360)`。IMU 的 roll/pitch 会写入状态，但 IMU yaw/磁航向不会进入公开 `heading_deg`。
- `has_gnss`/`has_imu` 只表示曾收到过对应来源；当前没有新鲜度超时。所有有效位都应当按当前快照字段解释。

### OfflineMapService

- 单例构造时从 `storage_dev_get_base_path(STORAGE_DEV_0)` 得到基路径，拼接 `YHMAP` 作为固定包根，并在启动时做一次包发现和状态分类。`isRunning()` 表示基路径解析/服务构造成功，不表示包为 `READY`。
- 状态：`READY`、`PACKAGE_MISSING`（目录或必需文件缺失/不是普通文件）、`PACKAGE_INVALID`（manifest 读取失败或字段不合法）、`PACKAGE_CORRUPT`（二进制文件尺寸/头部初检失败，或视口查询时读取瓦片失败）。状态只通过 `getPackageStatus()` 查询。
- 包根固定为 `<storage_base>/YHMAP`，必需文件为 `MANIFEST.JSN`、`TILES.BIN`、`LMARK.BIN`。manifest 最多读取 4096 字节，按当前手工字段解析校验 `schema_ver=1`、区域/包标识、`WGS84`、固定 bbox、`12×12`、`tile_px=256`、文件格式名等字段；二进制初检至少 2368 字节且前 64 字节可读。该检查是浅校验，不是完整包验收。
- `evaluateViewport()` 先要求服务运行、包 `READY`、视口宽高非零、中心经纬度有限；不满足返回 `VIEW_UNAVAILABLE`。覆盖区外返回 `OUT_OF_COVERAGE`。覆盖边界为 `south < lat <= north`、`west <= lon < east`。
- 覆盖区内：`request.heading_valid` 为真时选择 `HEADING_UP`，否则 `NORTH_UP`。当前实现只根据中心点选一个 256×256 瓦片，将其重采样到请求视口；`HEADING_UP` 时围绕视口中心反向旋转采样。叠层为 `1bpp`、LSB-first、每行 `ceil(width/8)` 字节的 `BITMAP_1BPP_VIEW`。
- 若叠层有效但全为 0，则返回 `VIEW_READY` 且叠层 `EMPTY/NONE`；若瓦片读取/构建失败，则把包状态置为 `PACKAGE_CORRUPT` 并返回不可用响应。`landmarks` 当前不填充，`LMARK.BIN` 只参与存在性和浅尺寸校验，尚未读取地标内容。
- 当前实现只是薄切片：单瓦片重采样不等同于真实地理配准/多瓦片地图，HMI 不能宣称轨迹与道路已配准。目标格式与完整约束以 [MAP-1 契约](MAP-1-yuhang-package-contract.md) 为准。

## 子组件文档

本目录没有独立子目录子组件；两个服务是同级实现。相关文档：

- [MAP-1 Yuhang Package Contract](MAP-1-yuhang-package-contract.md)：离线地图包目标契约、字段和状态边界。
- [location/README.md](../location/README.md)：上游 GNSS 数据契约。
- [attitude/README.md](../attitude/README.md)：上游姿态数据契约。
- [include/navigation/README.md](../include/navigation/README.md)：公开头文件导航。

## 基线规则

- 公开 `heading_valid` 只能来自有效 GNSS 位置 + 移动状态 + 有限 `true_track`；禁止把 IMU 磁 yaw 提升为公开航向。`moving` 只取 GNSS 速度阈值。
- 有效性字段必须真实；不要用 `has_gnss`/`has_imu` 代表当前数据新鲜，不要在无数据时伪造 fix 或位置。当前没有 staleness 机制，新增前必须显式设计并更新契约。
- `NavigationStateService` 只负责状态映射与发布，不负责里程积分、地图渲染或持久化；`OdoTripService` 订阅它来计算里程。
- 地图文件路径、文件名、manifest 字段、瓦片编号、偏移和解析错误只能存在于 `OfflineMapService` 及其契约文档中；HMI 只能看到 `OfflineMapViewportResponse` 的公开状态/叠层字段。
- 离线地图基线是单包、单分辨率、固定 `/data/YHMAP`、WGS84、`12×12×256`、1bpp 北向数据。未经契约升级不得增加包选择、目录扫描、压缩或改变边界规则。
- `evaluateViewport()` 是同步调用，可能做文件读取和逐像素重采样；不要在高频路径调用。返回叠层前要同时检查 `viewport_status`、`road_overlay_state`、`road_overlay_format`、尺寸和 payload 长度。
- 对 `OfflineMapViewportResponse` 的消费必须以服务返回的 `orientation_mode` 为准，不能只凭请求的 `heading_valid` 推断实际旋转。

## 使用说明

- 在 `main` 中依次创建 `NavigationStateService::instance()`、`OdoTripService::instance()`、`OfflineMapService::instance()`。`NavigationStateService` 会自动启动上游单例；`OfflineMapService` 依赖 `storage_dev_init` 已完成。
- 订阅导航状态：

```cpp
auto &nav = Navigation::NavigationStateService::instance();
auto id = nav.subscribe([](const Navigation::NavigationState &state) {
    if (state.position_valid) { /* state.latitude / longitude ... */ }
});
if (auto latest = nav.getLatestState(); latest) { /* 读取副本 */ }
nav.unsubscribe(id);
```

- 请求地图视口时检查 `package_status` 与 `viewport_status`；只有 `VIEW_READY` 且叠层字段为 READY、格式为 `BITMAP_1BPP_VIEW`、尺寸匹配且 payload 足够时才可绘制。`VIEW_READY` 仍可能没有可见道路（叠层 EMPTY）。
- `getPackageStatus()` 可在任意时刻读取当前状态；一旦在视口查询中判为损坏，会保持 `PACKAGE_CORRUPT` 直到重新构造服务（没有热重载 API）。
- 详细格式、manifest 必需字段、查找示例和失败语义见 [MAP-1 契约](MAP-1-yuhang-package-contract.md)。

## 开发方法

### 既定架构

`NavigationStateService` 是 GNSS/IMU 到 UI/里程的唯一状态汇合点；`OfflineMapService` 是地图文件格式与视口数据的唯一所有者。HMI 只消费公开响应。新增导航或地图能力应在既定服务内演进，不改变上下游所有权。

### 设计路线

1. 先改契约：新状态字段写明单位/坐标系/有效性和时序，地图改动先改 [MAP-1 契约](MAP-1-yuhang-package-contract.md)，说明状态、几何、失败和预算影响。
2. 再改实现：状态映射放 `navigation_state_service.cpp`；包发现/格式/视口放 `offline_map_service.cpp`；不要把这些逻辑复制到 HMI。
3. 用最小样例和边界验证：坏 manifest/缺文件/坏瓦片、覆盖边界、零视口、方向无效回退、全零叠层等；再执行 `idf.py build`。
4. 完成后更新本 README、相关头文件导航、契约文档和 `WORKLOG.md`；若实现尚未达到契约，必须在文档中明确“当前实现/目标契约”的差距。

## 禁止行为

- 禁止用 IMU yaw/磁航向填充公开 `heading_valid`，禁止把 `true_track` 未通过位置/移动门控时当作有效航向。
- 禁止 HMI、`main` 或其他组件读取 `YHMAP` 路径、解析 `MANIFEST.JSN`、选择瓦片或解释二进制错误；禁止绕过 `evaluateViewport()`。
- 禁止未经契约修改固定路径、文件格式、bbox、网格、状态枚举或 `orientation_mode` 语义；禁止把“浅尺寸校验通过”说成完整包校验。
- 禁止返回与尺寸/payload 长度不一致的 `BITMAP_1BPP_VIEW`，禁止把 `EMPTY` 叠层伪装成 READY，禁止忽略实际 `orientation_mode`。
- 禁止把当前单瓦片重采样描述为已完成多瓦片/地理配准地图，禁止在 HMI 中隐藏 `PACKAGE_INVALID`/`PACKAGE_CORRUPT` 状态或静默回退到伪造数据。
- 禁止在发布回调中做地图文件 I/O 或长耗时渲染；禁止无锁读写 `latest_state_` 或地图状态。
