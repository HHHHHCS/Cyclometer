# hmi/ui/lvgl 子组件

`Hmi::Ui::LvglUi` 是 `Ui::View` 的 LVGL 8.4 实现，负责固定 320×240 横屏的黑白高对比骑行码表界面：对象树、样式/字体、页面、地图与 splash 绘制、按键到 `Ui::Command` 的映射。它只通过 `Ui::Platform` 使用显示/内存/地图能力，不直接访问硬件或业务服务。

- 源码：[lvgl_ui.hpp](../../../../../components/apps/hmi/ui/lvgl/lvgl_ui.hpp)、[lvgl_ui.cpp](../../../../../components/apps/hmi/ui/lvgl/lvgl_ui.cpp)
- 契约：[../ui_types.hpp](../../../../../components/apps/hmi/ui/ui_types.hpp)

## 架构

```text
UiProxy -> LvglUi.initialize(Platform&, 320, 240)
             ├─ 分配 draw_buf(320×24 px)、map_buf(292×142)、splash_buf(160×136)（经 Platform）
             ├─ lv_disp_drv_register + buildUi(): Topbar / Ride / Route / Control / Splash
             ├─ update(Model): advanceTick -> 更新对象（脏检查）-> updateMap（≤250ms 节流）-> lv_refr_now
             └─ flushCb -> presentArea -> 中性灰度 LUT -> Platform::present
```

- `initialize()` 拒绝任何非 `320×240` 尺寸；`lv_init()` 幂等，从不调用 `lv_deinit()`，只移除自己的 display（`lv_disp_remove()`）并释放通过 `Platform` 分配的缓冲。
- 页面枚举为 `Ride / Route / Control`；启动时 `splash_active_` 覆盖约 1250 ms，完成后隐藏 splash 并显示 `Ride`。`Key0` 短按切页，`Key1` 在 Control 选行、其它页切换方向，`Key3` 在 Control 执行当前行、其它页切换/重置秒表；其他键/事件无动作。splash 中 `Key0/Key1/Key3` 短按可提前结束。
- UI 调色只使用 ink（0x000000）与 paper（0xFFFFFF）。flush 前将 RGB565 通过亮度映射到精确中性灰（R=G=B）的 LUT；地图/splash 画布是黑白软件光栅。不能使用颜色作为唯一状态编码。
- 地图只在 `Ride/Route` 页按脏标记刷新并限制最小间隔 `250 ms`；通过 `Platform::fetchMapOverlay()` 获取叠层，使用 `overlay.heading_up` 决定实际方向。`MapOverlay` 的像素为 1bpp LSB-first，每行字节数为 `ceil(width/8)`。
- `flushCb()` 无论 `present()` 返回什么都会调用 `lv_disp_flush_ready()`，避免 LVGL 永久等待；`presentArea()` 会把区域裁剪/检查到注册分辨率后转发。`update()` 只在当前调用线程运行。

## 子组件文档

无独立子目录子组件。上层适配与状态见 [../../ui_proxy/README.md](../../ui_proxy/README.md)，接口见 [../README.md](../README.md)。

## 基线规则

- 固定 `320×240` 横屏；不要把尺寸改为动态而不修改 `initialize()`、布局几何、`UiProxy` 和文档。显示像素为 RGB565，黑白高对比与中性灰度 LUT 必须保留。
- 不创建线程/定时器，所有 LVGL 对象只在 `initialize()` 所在线程被访问；定时推进用 `advanceTick()`，刷新由调用方 `update()` 驱动。
- 所有动态缓冲都经 `Platform::allocateBuffer()/freeBuffer()`；关闭时释放全部三个缓冲并清除 LVGL 指针，不能调用 `lv_deinit()` 破坏共享核心。
- `handleInput()` 只返回 `Command`，不直接修改 `Settings`、背光或业务服务；页面/选中行状态由 View 自己维护。当前按键映射与页面切换规则是基线。
- 地图请求的方向字段必须传给服务，显示方向必须以 `overlay.heading_up` 为准；payload 不可用或方向未知时不得假设为有效地图。叠层按 1bpp 位序读取，不改变位序。
- `flushCb()` 必须始终向 LVGL 报告 flush ready；`present()` 失败不能造成 LVGL 死等。splash 首帧、地图脏检查/节流和控件增量更新保持低开销。

## 使用说明

由 `UiProxy` 通过 `std::unique_ptr<Ui::View>` 创建并调用；外部不要直接创建 LVGL 对象或调用其实现细节。

```cpp
Hmi::Ui::LvglUi view;
if (!view.initialize(platform, 320, 240)) { /* 失败 */ }
view.update(model);                         // 只读 Model；含地图/页面更新
auto cmd = view.handleInput(event);          // optional<Ui::Command>
view.shutdown();
```

- `handleInput()` 只处理 `ShortPress`/`LongPress`；`Press` 返回 `std::nullopt`。页面切换只改 View 内部状态，不向 `UiProxy` 返回命令；设置动作以 `CommandType` 返回给 proxy。
- `update()` 会按 `Model.settings` 反映方向/自动调光等状态；设置值由 `UiProxy` 在 `UiStore` 中应用，View 不自行保存。
- 修改页面或按键后至少执行 `idf.py build`，并在 320×240 面板上检查首帧、切页、计时与地图方向。

## 开发方法

### 既定架构

`LvglUi` 是只读 `Model` + `InputEvent` → `Command` 的视图；`UiProxy` 是状态/副作用层，`Platform` 是显示/内存/地图能力层。新页面、控件或按键动作必须沿用这一模型，不把业务逻辑复制进 LVGL 回调。

### 设计路线

1. 先在 `ui_types.hpp` 定义需要的新 `Model` 字段或 `CommandType`，并更新 `ui/README.md`。
2. 在 `buildUi()`/对应 `build*()` 中创建控件，在 `update*()` 中按脏检查更新文本/样式；在 `handleInput()` 中把按键映射到新命令或页内状态。
3. 若需要新的地图/绘制能力，先扩展 `Ui::Platform` 及 `UiProxy` 实现，不在本文件直接调用显示/存储 API；需要新缓冲仍经 `Platform`。
4. 用 `idf.py build` 和面板验证检查 320×240、首帧、切页、地图方向及 flush；更新本 README 和上层文档。

## 禁止行为

- 禁止在本文件调用 `display_dev_*`、`input_dev_*`、`NavigationStateService`、`OdoTripService`、`OfflineMapService`、NVS 或文件系统；禁止创建线程或绕过 `Platform` 分配内存。
- 禁止直接修改 `Ui::Settings`、亮度/背光或业务状态；按键只能返回 `Ui::Command` 或修改 View 自己的页内选择状态。
- 禁止改变 320×240 约束、黑白主题、中性灰度归一化、1bpp 位序、地图实际方向语义、splash/切页/按键映射而不更新契约与文档。
- 禁止在 `flushCb()` 中跳过 `lv_disp_flush_ready()`、在对象销毁后继续使用 LVGL 指针、调用 `lv_deinit()`，或把 `present()` 失败当作成功。
- 禁止每帧重建全部控件/重复分配、把不可用叠层画成有效地图，或用颜色作为唯一状态信息。
