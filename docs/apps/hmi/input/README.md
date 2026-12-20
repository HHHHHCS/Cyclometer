# hmi/input 子组件

`Hmi::InputDriver` 是 HMI 内唯一直接访问 `input_dev_*` 的适配器：把 BSP 的 `InputKeyEvent` 映射为 `Ui::InputEvent`，每次调用取一个语义事件。它不拥有按键队列、扫描线程或页面路由。

- 源码：[input_driver.hpp](../../../../components/apps/hmi/input/input_driver.hpp)、[input_driver.cpp](../../../../components/apps/hmi/input/input_driver.cpp)

## 架构

```text
UiProxy.run() -> InputDriver.read(Ui::InputEvent&) -> input_dev_read_key_event(INPUT_DEV_0)
                                                       │ 成功
                                                       ▼
                          key_id 0..5 -> Ui::Key::Key0..Key5；event_type -> Press/ShortPress/LongPress
```

- `initialize()` 调用 `input_dev_init(INPUT_DEV_0)`；失败只告警并返回 `false`，保持“仅显示”降级。`shutdown()` 仅在已初始化时调用 `input_dev_deinit()`。
- `read()` 先清空输出事件；未初始化或底层读取非零时返回 `false`。`INPUT_KEY_NONE`/未知按键、`INPUT_KEY_EVENT_NONE`/未知事件也返回 `false`；成功时复制 `duration_ms`。
- 没有内部缓冲、线程或重试循环；每次只读一个事件，连续排空由 `UiProxy::run()` 负责（每次最多 8 个）。

## 子组件文档

无独立子目录子组件。上层调度与页面路由见 [../README.md](../README.md) 和 [../ui/lvgl/README.md](../ui/lvgl/README.md)。

## 基线规则

- `InputDriver` 是 HMI 内唯一 `input_dev_*` 调用点；BSP 的键编号到 `Ui::Key`、事件类型到 `Ui::KeyEventType` 的映射属于本适配器。
- 输入初始化失败是允许的降级，不得阻止屏幕/UI 启动；但 `HmiMonitor` 必须据此禁用自动调光，避免屏幕变暗后无法恢复。
- `read()` 必须保持“无事件/错误/未识别 → `false`，有事件 → `true`”的语义，并在每次调用开始时重置输出参数。
- 不在此做按键分类/长按判定（BSP 已给出语义事件）、不持有事件队列、不做页面路由、不调用 LVGL 或任何服务。

## 使用说明

由 `UiProxy::Impl::run()` 在 HMI 调度线程内循环调用；不要从其它线程并发调用。上层按 `Ui::InputEvent{key,type,duration_ms}` 处理；当前 UI 只响应 ShortPress/LongPress，Press 可被读取但不产生动作。

```cpp
Hmi::InputDriver input;
if (!input.initialize()) {
    // 仅显示模式；monitor 会禁用 auto-dim
}
Hmi::Ui::InputEvent event;
while (input.read(event)) {
    // event.key / event.type / event.duration_ms
}
input.shutdown();
```

## 开发方法

### 既定架构

`InputDriver` 只是 BSP 输入接口到 UI 事件契约的窄适配器；事件产生和队列在 BSP，事件消费、路由和页面状态在 `UiProxy`/`LvglUi`。新增按键能力先扩展 BSP 公共输入契约，再在此做显式映射。

### 设计路线

1. 在 BSP `input.h` 增加键/事件语义并确认现有事件类型兼容。
2. 在 `input_driver.cpp` 更新 `mapKey`/`mapEventType`，保持未知值返回 `false`，不改变 `read()` 单事件语义。
3. 如 UI 需要新动作，在 `ui/ui_types.hpp` 与 `ui/lvgl`/`ui_proxy` 处理，不在本适配器内写业务。
4. 做 `idf.py build` 与按键验证；更新本 README 和上层文档。

## 禁止行为

- 禁止在 `InputDriver` 之外直接调用 `input_dev_*`；禁止在本类创建线程、队列、重试/扫描循环或页面状态。
- 禁止把输入初始化失败当作 HMI 启动失败，也禁止在输入不可用时保留自动调光。
- 禁止忽略/伪造 `duration_ms`、把未识别的键或事件当有效事件，禁止在本类调用 LVGL、显示、存储或业务服务。
- 禁止未经 BSP 契约更新就改变按键编号/事件类型映射。
