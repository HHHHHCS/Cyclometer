# hmi 组件

`hmi` 负责骑行码表的显示、按键输入、背光策略、界面状态和 LVGL 渲染。`Hmi::HmiMonitor` 是对外门面与唯一调度所有者；它把屏幕、输入、背光和 UI 适配拆成可独立验证的子组件。HMI 不订阅业务服务，业务数据由 `UiProxy` 内部订阅并转成 `Ui::Model`。

- 源码：[components/apps/hmi](../../../components/apps/hmi/)
- 公共接口：[hmi_monitor.h](../../../components/apps/include/hmi/hmi_monitor.h)
- 编排实现：[hmi_monitor.cpp](../../../components/apps/hmi/hmi_monitor.cpp)
- 详细设计：[hmi-architecture.md](hmi-architecture.md)

## 架构

```text
main -> HmiMonitor（唯一 20 ms 调度线程）
           ├─ ScreenDriver ─────────────> display_dev_*（唯一显示访问）
           ├─ BacklightManager ────────> ScreenDriver.setBacklightPercent()
           ├─ InputDriver ─────────────> input_dev_*（唯一输入访问）
           └─ UiProxy ─┬─> Ui::LvglUi（Ui::View 唯一实现）
                       ├─ 订阅 NavigationStateService / OdoTripService -> UiStore
                       ├─ 调 OfflineMapService.evaluateViewport()
                       └─ Platform::present/allocateBuffer/freeBuffer -> ScreenDriver / heap
```

- `HmiMonitor::Impl` 构造时按“屏幕 → 背光输出 0% → 输入（best-effort）→ 清屏 → UiProxy”顺序启动，然后配置 24 KiB 栈的 `hmi_monitor` 线程，每 20 ms 调一次 `UiProxy::run()`。失败回滚顺序为 `UiProxy::stop → InputDriver::shutdown → BacklightManager::shutdown → ScreenDriver::shutdown`。
- `UiProxy::run()` 每次最多取 8 个输入事件，调用 `View::handleInput()`，把返回的 `Ui::Command` 应用到内部 `UiStore`，构建 `Ui::Model`，在锁外调用 `View::update()`，最后返回 `ok/input_activity/brightness_percent/auto_dim_enabled` 给 monitor。
- `UiStore` 是业务数据、设置、轨迹和秒表的唯一状态所有者，所有跨线程访问都在其互斥量内；订阅回调只捕获 `weak_ptr<UiStore>`。导航/骑行订阅在 `UiProxy::start()` 中建立，停止时退订；每次 `start()` 都创建新的 store。
- 界面固定为 `240×320` 竖屏、黑白高对比主题（ink/paper，无彩色语义；抗锯齿灰度经 `neutral_lut_` 归一化），由 `Ui::LvglUi` 在调用线程渲染，使用 LVGL 8.4。页面为 `Ride / Route / Control`，开机先显示 `1250 ms` 的 splash。地图只在 Route 页刷新，并在 UI 内按 `250 ms` 节流。
- `UiProxy::fetchMapOverlay()` 将 `Ui::MapOverlayRequest` 映射为 `OfflineMapViewportRequest`；只把服务返回的可用 `1bpp` 叠层交给 UI，并以响应中的 `orientation_mode` 设置 `overlay.heading_up`。

## 子组件文档

| 子组件 | 文档 | 职责 |
| --- | --- | --- |
| screen | [hmi-screen.md](hmi-screen.md) | HMI 唯一直接调用 `display_dev_*` 的适配器 |
| input | [hmi-input.md](hmi-input.md) | HMI 唯一直接调用 `input_dev_*` 的适配器 |
| backlight | [hmi-backlight.md](hmi-backlight.md) | 用户亮度、自动调光、空闲计时和 PWM 策略 |
| ui_proxy | [hmi-ui-proxy.md](hmi-ui-proxy.md) | `Ui::Platform` 实现、`UiStore`、命令应用与订阅 |
| ui | [hmi-ui.md](hmi-ui.md) | 固定 `Ui::Model/Command/Platform/View` 契约与 LVGL 竖屏视图 |
| ui/lvgl | [hmi-ui-lvgl.md](hmi-ui-lvgl.md) | LVGL 8.4 视图实现、页面、绘制和按键到命令的映射 |

详细的分层理由、数据流、刷新/背光/地图细节见 [hmi-architecture.md](hmi-architecture.md)。

## 基线规则

- `HmiMonitor` 只做生命周期、调度和结果转交，不直接访问 `Ui::View`、不订阅业务数据、不搬运导航/骑行字段；它通过 `UiRunResult` 消费 UI 设置并把背光控制交给 `BacklightManager`。
- `ScreenDriver` 是 HMI 内唯一调用 `display_dev_*` 的类；`InputDriver` 是唯一调用 `input_dev_*` 的类；LVGL API 只存在于 `ui/lvgl`；背光 PWM 只通过 `ScreenDriver::setBacklightPercent()` 输出。任何新增硬件访问都要回到对应适配器。
- 除 `HmiMonitor` 的唯一调度线程外，HMI 不创建渲染/输入线程。`UiProxy::run()`、`View::update()`、`View::handleInput()` 都在该线程串行执行；UI 不能直接修改 `UiStore` 或调用业务服务。
- UI 固定要求 `240×320`，`LvglUi::initialize()` 对其它分辨率返回失败。显示像素由 `Platform::present()` 以主机序 RGB565 提交，`Ui::Rect` 为半开区间 `[x1,x2)×[y1,y2)`。
- 视觉基线是黑白 ink/paper 高对比，不依赖颜色编码传达状态；LVGL 文字/圆角抗锯齿只能经中性灰度 LUT 输出。`Ui::View` 只返回 `Ui::Command`，设置由 `UiProxy` 应用。
- 背光初始输出必须为 0%，直到首个成功 `UiProxy::run()` 后 `activate()` 才点亮。默认用户亮度 100%，自动调光默认关；开启且输入可用时，20 s 无有效按键降到 `min(50, 用户亮度)`，按键立即恢复。`InputDriver` 初始化失败时 monitor 必须强制禁用自动调光。
- 业务数据到 UI 的映射保持为 `UiProxy/UiStore` 的只读 `Model`：`gnss_valid=nav.has_gnss`、`position_valid=nav.position_valid`、`heading_valid=nav.heading_valid`、`clock_valid=nav.clock_valid`、`altitude_valid=nav.has_gnss && fix_type==FIX_3D`；`ride_valid` 表示收到过 `RideMetrics`。地图实际方向必须以服务响应为准。
- `Ui::Settings` 当前默认值：亮度 `100`、`auto_dim=false`、`orientation=HeadingUp`；轨迹最多 256 点、相邻点至少 1.5 m；这些状态不持久化，HMI 重启后重置。不要把显示缓存当成业务真值。
- 订阅生命周期使用 `weak_ptr`，`stop()` 先置停止标志并退订，再 `view.shutdown()`、释放 store；不得让回调捕获 `Impl` 裸指针。

## 使用说明

`Hmi::HmiMonitor::instance()` 构造即尝试启动；`main` 只检查 `isRunning()`。屏幕、背光、清屏或 UI 启动失败会回滚并继续无 HMI 运行；输入失败只降级为无按键显示，并禁用自动调光。无独立公共 `start()`/`stop()`。

### 页面与按键

- 五个有效键按实物方向映射：`Key3` 上（P00）、`Key2` 下（P03）、`Key5` 左（P02）、`Key0` 右（P05）、`Key4` 确认/中键（P01）。页面按 `Ride → Route → Control → Ride` 循环，左/右为上一页/下一页；Control 列表用上/下移动选中行（回绕），确认进入编辑；编辑态上/右增加、下/左减小并切换预览，确认保存并返回列表。`Route` 确认切换地图方向，上/下在该页无动作。
- `Ride` 确认短按暂停/继续计时；长按进入重置确认态，此时确认提交 `ResetTimer`，任一方向取消。`Control` 顺序为亮度（40/60/80/100，上/右增加、下/左减小并限幅）、自动调光（ON/OFF，任一方向切换预览）、地图方向（HeadingUp/NorthUp，任一方向切换预览）。P04/KEY1 已从扫描表移除并用于按键公共端接地。`Press` 与未知事件被忽略，splash 期间任一方向短按结束 splash，确认不结束。
- P00/P01/P02/P03/P05 的扫描分别使用 bit0/bit1/bit2/bit3/bit5。五向开关公共端 P04 接地并通过 `XL9555_PORT0_RESERVED_MASK` 防止被误配为输出。
- 轨迹点只来自 `NavigationStateService` 的有效、有限且非 `(0,0)` 的位置，且受 1.5 m 最小间距与 256 点上限约束；设置、轨迹和秒表都在 `UiStore` 内存中，不跨启动保存。

```cpp
auto &hmi = Hmi::HmiMonitor::instance();
if (!hmi.isRunning()) {
    // HMI 启动失败或输入降级时仍需保持主循环；查看 monitor 日志
}
```

开发时优先用 [hmi-architecture.md](hmi-architecture.md) 中的“如何扩展”和验证章节；修改 UI 命令、页面或按键后至少执行一次 `idf.py build`，并在有屏设备上检查背光时序和实际交互。

## 开发方法

### 既定架构

`HmiMonitor → UiProxy → Ui::View → Platform → ScreenDriver` 的单调度线程分层，以及“驱动只通过对应适配器、View 只返回 Command、业务订阅只在 UiProxy”是既定架构。新页面、新命令、新设置必须沿这条链扩展，不新增并行状态所有者或线程。

### 设计路线

1. 先定义只读数据契约：在 `ui/ui_types.hpp` 的 `Model`/`Settings` 加字段或新 `CommandType`，说明单位、有效位和默认值；同步更新 `UiProxy` 的 `UiStore::buildModel()` 与文档。
2. 页面与按键在 `ui/lvgl` 实现：在 `buildUi()/`buildRide()` 等构建对象，在 `update*()` 做脏检查更新，在 `handleInput()` 把按键映射成 `Command`；不要在 View 内改设置或调用服务。
3. 命令副作用只在 `UiProxy::Impl::applyCommand()` 应用并记录前后值；需要背光/硬件动作时由 monitor 消费 `UiRunResult`，再走 `BacklightManager` 或对应 driver。
4. 新平台能力先扩展 `Ui::Platform` 并更新 `UiProxy` 实现，再让 `LvglUi` 使用；新业务数据只在 `UiProxy` 订阅并加锁拷贝。最后做 `idf.py build`、必要的界面/按键验证，并更新本 `hmi.md`、子组件文档和 `WORKLOG.md`。

## 禁止行为

- 禁止让 `HmiMonitor` 直接调用 LVGL、`Ui::View` 方法（除 `UiProxy` 转发）或订阅导航/骑行服务；禁止除 `ScreenDriver`/`InputDriver` 之外的 HMI 代码直接调用 `display_dev_*`/`input_dev_*`。
- 禁止在 `UiProxy` 或 `LvglUi` 内创建线程、定时任务或直接访问 `UiStore` 的未加锁状态；禁止在订阅回调里做重活、渲染或文件 I/O。
- 禁止 `Ui::View` 直接改 `Ui::Settings`、写 NVS、调用 `NavigationStateService`/`OdoTripService`/`OfflineMapService`，或把地图路径、manifest 字段、瓦片编号泄漏进 UI。
- 禁止在首帧成功前点亮背光；禁止输入不可用时允许自动调光；禁止绕过 `BacklightManager` 的亮度/空闲/恢复策略直接写 PWM。
- 禁止硬编码其它分辨率并忽略 `240×320` 限制；禁止新增依赖颜色的状态编码、绕过中性灰度归一化或在 flush 中跳过 `lv_disp_flush_ready()`。
- 禁止忽略服务返回的 `overlay.heading_up` 并自行假设方向；禁止把 `EMPTY` 或 payload 不完整的叠层当有效地图绘制。
- 禁止绕过 `Ui::Command` 让按键直接改变系统状态，禁止在 `UiStore` 中复制业务真值之外的状态机，禁止更改秒表暂停/恢复语义而不更新文档与测试。
