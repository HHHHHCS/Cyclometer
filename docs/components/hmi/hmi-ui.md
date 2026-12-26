# hmi-ui 子组件

`hmi/ui` 定义 HMI 的稳定 UI 契约，并提供 LVGL 视图实现。`ui_types.hpp` 是 `UiProxy` 与 `View` 之间的类型边界；`lvgl` 是当前唯一的 `Ui::View` 实现。这里不访问业务服务或硬件设备。

- 契约头文件：[ui_types.hpp](../../../components/apps/hmi/ui/ui_types.hpp)
- 源码目录：[components/apps/hmi/ui](../../../components/apps/hmi/ui/)

## 架构

```text
UiProxy（调用方）── 只依赖 ──> Ui::View / Ui::Platform / Ui::Model / Ui::Command
                                      │
                                      └── 实现：Ui::LvglUi（ui/lvgl）
```

- `Ui::View`：`initialize(Platform&, width, height)`、`update(const Model&)`、`handleInput(const InputEvent&) -> optional<Command>`、`shutdown()`。View 只读 Model、返回 Command；副作用由调用方应用。
- `Ui::Platform`：`present(Rect, uint16_t* rgb565)`、`allocateBuffer()`/`freeBuffer()`、`fetchMapOverlay(MapOverlayRequest)`。由 `UiProxy` 实现，View 不直接调用显示/堆/地图服务。
- 数据契约：`Rect` 为半开区间；`Key` 为 Key0..Key5/None；`KeyEventType` 保留 Press/ShortPress/LongPress；`Model` 包含速度、航向、位置/时钟/高度有效位、fix、计时、里程、设置与轨迹；`Settings` 为亮度、自动调光、方向；`Command` 带 `CommandType` 与可选的 `brightness_percent` 目标值；`CommandType` 为亮度循环/设置亮度/自动调光/方向/秒表切换/重置。
- `MapOverlayRequest` 带视口宽高、中心经纬度、`position_valid`、`heading_up`、`heading_deg`；`MapOverlay` 的 `state` 为 0 空/1 就绪，`pixels` 为 1bpp 行位图，`heading_up` 表示服务实际返回的方向。
- `ui_types.hpp` 不包含 LVGL 头文件，保持调用方无需了解渲染器；`lvgl` 隐藏所有 LVGL 类型与内存细节。

## 子组件文档

| 子组件 | 文档 | 说明 |
| --- | --- | --- |
| lvgl | [hmi-ui-lvgl.md](hmi-ui-lvgl.md) | LVGL 8.4 的 `Ui::View` 实现、页面、样式与按键路由 |

## 基线规则

- `ui_types.hpp` 是跨 `UiProxy`/`View` 的唯一数据契约；字段/枚举变化必须同步更新两端和文档，不能只改一处。
- View 是“只读 Model + 输入 → optional<Command>”，不得直接修改 `Settings`、调用服务、读写 NVS、访问显示/输入驱动或创建线程。所有显示输出只能经 `Platform`。
- `Rect` 必须保持半开区间 `[x1,x2)×[y1,y2)`；`present()` 的像素是主机序 RGB565。`MapOverlay` `state=0` 表示空，`state=1` 才表示 1bpp 就绪，`heading_up` 必须复制实际响应方向。
- `Model` 的有效位必须来自上游：`position_valid`、`heading_valid`、`clock_valid`、`altitude_valid`、`ride_valid` 不得由 View 推断成真；UI 只决定如何显示无效/降级状态。
- 调用方负责串行化 `View` 和 `Platform` 的使用；View 不承诺线程安全。View 的初始化失败后必须能安全 `shutdown()`；内存通过 `Platform` 分配/释放。
- 新增页面/控件优先复用现有黑白高对比样式与固定 240×320 竖屏布局，不改变 `ui_types` 的公共语义来偷渡业务状态。

## 使用说明

`UiProxy` 以 `std::unique_ptr<Ui::View>` 持有 `Ui::LvglUi`。新增 View 实现时实现 `Ui::View` 并遵守同一 `Platform` 契约；调用顺序为 `initialize → update/handleInput* → shutdown`，所有调用在同一调度线程。

```cpp
Hmi::Ui::Model model;
Hmi::Ui::InputEvent event;
auto command = view->handleInput(event); // nullopt 或 Ui::Command
if (command) { /* 调用方（UiProxy）应用并决定副作用 */ }
view->update(model);                     // 只读模型
```

- `Ui::CommandType::None` 不是有效动作；`UiProxy` 对未知类型忽略。
- `MapOverlayRequest.position_valid` 为假或视口宽高为 0 时，调用方应直接得到空 overlay；View 不要用模型坐标伪造请求。
- 当前唯一实现与页面/按键细节见 [hmi-ui-lvgl.md](hmi-ui-lvgl.md)。

## 开发方法

### 既定架构

`ui_types.hpp` 是 View 与 proxy 之间的窄契约；`UiProxy` 负责状态与副作用，`Ui::LvglUi` 负责呈现与输入到命令的映射。新 UI 功能先在契约中表达只读模型或命令，再在 `lvgl` 中实现；不要绕过契约直接依赖 `UiStore` 或服务。

### 设计路线

1. 明确 UI 需求对应 `Model` 的哪个只读字段，或 `CommandType` 的哪个动作；先改 `ui_types.hpp` 并更新本 `hmi-ui.md` 与 `hmi-ui-proxy.md`。
2. 在 `lvgl` 实现页面/绘制/按键到 `Command` 的映射；新页面只做显示和输入路由，不直接改变系统状态。
3. 在 `UiProxy` 实现命令副作用/Model 映射；若需要新的绘制/内存/地图能力，扩展 `Ui::Platform` 并由 `UiProxy` 提供。
4. 用 `idf.py build` 和界面验证检查固定尺寸、无效状态显示、按键流程；同步更新组件文档与 `WORKLOG.md`。

## 禁止行为

- 禁止在 `ui_types.hpp` 中包含 LVGL/ESP-IDF 实现头文件，或让 View 依赖 `UiStore`、服务单例和文件系统。
- 禁止 View 直接调用 `display_dev_*`/`input_dev_*`、创建线程、访问 NVS、改 `Settings` 或绕过 `Command`。
- 禁止把 `Model` 无效位伪装成有效、用 View 自己的缓存代替 `UiStore` 业务状态、或在 View 中解析地图 manifest。
- 禁止改变 `Rect` 半开区间、`MapOverlay` 状态含义、`heading_up` 语义、`CommandType` 的既有值含义而不做全局契约更新。
