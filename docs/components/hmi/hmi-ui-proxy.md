# hmi-ui-proxy 子组件

`Hmi::UiProxy` 是 `Ui::Platform` 的实现，也是 HMI 的 UI 适配层：拥有唯一的 `Ui::View`（`Ui::LvglUi`）和 `UiStore`，订阅导航/骑行服务，把业务状态映射为 `Ui::Model`，应用 `Ui::Command`，并转发地图叠层请求。它不创建线程、不直接调用 LVGL、不访问显示或输入设备。

- 源码：[ui_proxy.hpp](../../../components/apps/hmi/ui_proxy/ui_proxy.hpp)、[ui_proxy.cpp](../../../components/apps/hmi/ui_proxy/ui_proxy.cpp)
- UI 契约：[hmi-ui.md](hmi-ui.md)

## 架构

```text
NavigationStateService ─┐ (subscribe, weak_ptr<UiStore>)
OdoTripService ─────────┴─> UiStore（mutex；最近值/设置/轨迹/秒表）
                                  │ buildModel()（锁内拷贝）
                                  ▼
UiProxy.run(): InputDriver.read()*<=8 -> View.handleInput() -> applyCommand() -> UiStore
               Model -> View.update() -> LvglUi flush -> Platform::present() -> ScreenDriver
               OfflineMapService.evaluateViewport() <- fetchMapOverlay() <- LvglUi
```

- `start(screen,input,width,height)` 校验尺寸和屏幕状态；创建新 `UiStore` 与 `std::make_unique<Ui::LvglUi>()`，初始化视图，订阅 `NavigationStateService` 与 `OdoTripService`（回调只捕获 `weak_ptr<UiStore>`），订阅后立即取一次最新值。任一订阅失败会退订并清理。
- `UiStore`：持有 `latest_navigation_`、`latest_ride_`、`settings_`、`track_points_` 和秒表。导航更新时，只在 `position_valid`、坐标有限且不同时接近 `(0,0)` 时追加轨迹；与上一点按近似平面距离计算，小于 1.5 m 忽略，达到 256 点丢最旧。所有跨线程访问都由 `mutex_` 保护，`buildModel()` 在锁内拷贝。
- `run()` 最多消费 8 个输入事件；每个 `Ui::InputEvent` 交给 `view_->handleInput()`，非空 `Command` 交给 `applyCommand()`。然后 `buildModel()`、在锁外 `view_->update(model)`，并返回 `ok`、`input_activity`、`brightness_percent`、`auto_dim_enabled`。
- `Ui::Settings` 默认值：亮度 100、自动调光关、方向 HeadingUp。命令副作用：`CycleBrightness` 保持旧接口按 `{40,60,80,100}` 循环；竖屏编辑提交 `SetBrightness`（仅接受 40/60/80/100 目标值）；切换自动调光/方向/秒表；重置秒表。秒表用 `steady_clock`，暂停期间时间不增长，恢复时累计暂停时长；Reset 回到运行态并清零。
- `Platform`：`present()` 转发 `ScreenDriver::present()`；`allocateBuffer()` 先尝试 `MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT`，失败回退 `MALLOC_CAP_8BIT`，`freeBuffer()` 用 `heap_caps_free()`。`fetchMapOverlay()` 在位置/尺寸无效时返回空；要求设置方向为 HeadingUp、请求 heading_up 且 `store.headingValid()` 才请求 heading-up；仅当响应 `road_overlay_state==READY`、格式 `BITMAP_1BPP_VIEW`、宽高非零且 payload 足够时才返回 `state=1`，`overlay.heading_up` 取服务返回的 `orientation_mode`。
- 生命周期：`stop()` 置运行位 false → 退订 → `view.shutdown()` → `store_.reset()` → 清空依赖；`run()` 每次用局部 `shared_ptr<UiStore>` 保证整轮存活。重新 `start()` 创建新 store，旧回调的 weak_ptr 不能命中新会话。

## 子组件文档

无独立子目录子组件；本类内部拥有 `UiStore`，并持有 [hmi-ui.md](hmi-ui.md) 定义的 `Ui::View` 实现 [hmi-ui-lvgl.md](hmi-ui-lvgl.md)。上层调度见 [hmi.md](hmi.md)。

## 基线规则

- `UiProxy` 是 HMI 内唯一订阅 `NavigationStateService`/`OdoTripService` 和调用 `OfflineMapService::evaluateViewport()` 的位置；业务数据只经 `UiStore` → `Ui::Model` 到 View，View 不直接访问服务。
- 不在 `UiProxy` 创建线程；`run()`、`start()`、`stop()` 由 `HmiMonitor` 的同一调度线程串行调用。`View::update()` 在 store 锁外执行；不要把锁带进 LVGL/渲染。
- 所有订阅回调只捕获 `weak_ptr<UiStore>`；不要在回调捕获 `Impl`/裸指针或持有 store 的跨帧裸引用。`stop()` 必须先退订并释放 view，再释放 store。
- `Ui::Settings` 的修改必须通过 `Ui::Command` 和 `applyCommand()`；UI 只读 `Model`。`Model` 的映射基线：导航有效位来自 `NavigationState`，`altitude_valid` 要求 `has_gnss && FIX_3D`，`ride_valid` 表示收到过骑行指标；`moving` 优先用 `RideMetrics`，否则用导航值。
- `fetchMapOverlay()` 只传公开的 `OfflineMapViewportRequest`，不得读取地图路径/文件；必须验证叠层状态、格式、尺寸与 `ceil(width/8)*height` 的 payload 长度。实际朝向以 `response.orientation_mode` 为准，不能自行推断。
- 轨迹与秒表语义属于 `UiStore` 契约：1.5 m 最小间距、256 点上限、暂停不计时、重置归零并运行。不要因 UI 刷新改变这些规则。
- `allocateBuffer` 的 PSRAM 优先/内部 RAM 回退与 `heap_caps_free` 配对是基线；不要混用其它释放器。

## 使用说明

由 `HmiMonitor` 构造后调用 `start(screen,input,width,height)`，在每 20 ms 调度中调用 `run()`；`isRunning()` 供 monitor 检查。UI 的 `View` 只在 `UiProxy` 内创建和销毁。

```cpp
Hmi::UiProxy proxy;
if (!proxy.start(screen, input, screen.width(), screen.height())) {
    // 由 HmiMonitor 回滚启动
}
Hmi::UiRunResult result = proxy.run();
// result.ok / input_activity / brightness_percent / auto_dim_enabled
proxy.stop();
```

- `run()` 在未运行、无 view 或 store 为空时返回 `ok=false`；monitor 会节流记录并按周期重试。
- `present()`/`allocateBuffer()`/`freeBuffer()`/`fetchMapOverlay()` 是 `Ui::Platform` 接口，由 `LvglUi` 在 `view.update()` 的 flush 过程中回调。
- `getLatestState()`/`getLatestMetrics()` 可能为空，`buildModel()` 保留默认值；消费方必须看有效位。

## 开发方法

### 既定架构

`UiProxy` 是业务世界与 UI 世界的唯一适配层：`UiStore` 管状态与锁，`Ui::View` 管显示与按键到命令，`Ui::Platform` 管绘制/缓冲/地图边界。新业务数据或设置必须先扩展 `Ui::Model/Command` 契约，再在这里接线。

### 设计路线

1. 在 `ui/ui_types.hpp` 增加只读 `Model` 字段、`Settings` 或 `CommandType`，明确单位和有效位；同步更新 [hmi-ui.md](hmi-ui.md)。
2. 在 `UiStore::buildModel()`/命令方法中实现状态变化；所有读取在锁内复制，跨帧不保存裸引用；需要新订阅时只捕获 `weak_ptr<UiStore>`。
3. 需要地图数据时扩展 `fetchMapOverlay()` 的请求/响应映射，保持 `OfflineMapService` 的公开边界；需要新平台能力时扩展 `Ui::Platform` 与 `ScreenDriver`。
4. 做 `idf.py build`、必要的生命周期/设置/地图边界验证，更新本 `hmi-ui-proxy.md`、上层文档与 `WORKLOG.md`。

## 禁止行为

- 禁止在 `UiProxy` 中直接调用 LVGL、`display_dev_*`、`input_dev_*`、文件系统或解析 `YHMAP`；禁止创建线程或让订阅回调直接 `view.update()`。
- 禁止回调捕获 `this`/`Impl` 裸指针或 `shared_ptr` 导致 store 泄漏；禁止在 `stop()` 之后让在途回调访问已释放 view。
- 禁止在持有 `UiStore` 互斥量时调用 `View::update()`/`present()`/`fetchMapOverlay()`；禁止在回调里做长 I/O 或等待显示传输。
- 禁止绕过 `Command` 让 UI 直接改 `Settings`；禁止把 `heading_valid`、`position_valid` 或地图状态改写成虚假有效；禁止忽略 payload 长度/格式检查。
- 禁止私自更改秒表、轨迹、亮度循环、默认设置或缓冲分配器的基线语义；变更必须先更新契约、测试与文档。
