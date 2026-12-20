# hmi/backlight 子组件

`Hmi::BacklightManager` 是屏幕背光策略的唯一所有者：用户亮度、自动调光、空闲计时、调光/恢复状态，以及经 `ScreenDriver` 输出最终 PWM 百分比。它不拥有线程或硬件 PWM 定时器。

- 源码：[backlight_manager.hpp](../../../../components/apps/hmi/backlight/backlight_manager.hpp)、[backlight_manager.cpp](../../../../components/apps/hmi/backlight/backlight_manager.cpp)

## 架构

```text
HmiMonitor scheduler (20ms) ── now_ms ──> BacklightManager
  initialize(): user=100%, auto_dim=off, output=0% via ScreenDriver
  activate(now): 首个成功 run 后点亮，记录 last_activity_ms
  setUserBrightness()/setAutoDim()/noteUserActivity()/tick()
        └─ applyBrightness() -> ScreenDriver.setBacklightPercent()
```

- 常量：默认用户亮度 100%，自动调光亮度 50%，空闲超时 20000 ms。所有时间参数是调用方传入的同一单调毫秒时钟，内部不读时钟、不建线程。
- `initialize()` 先强制输出 0%；`activate()` 仅首次且已初始化时点亮到用户亮度并记录活动时刻。`shutdown()` 在屏仍可用时尝试输出 0% 并复位状态。
- `setUserBrightness()` 钳制 >100；调光中保持 `min(50, 用户亮度)` 目标。`setAutoDim(true)` 从当前时刻重新开始空闲计时；关闭且正在调光时立即恢复用户亮度。`noteUserActivity()` 刷新计时并在调光时恢复。`tick()` 只在激活后检查 20 s 阈值和跟踪调光目标。
- 状态转换日志有 1 s 节流；亮度写入通过 `ScreenDriver`，不直接调用 GPIO/LEDC 或 `display_dev_*`。

## 子组件文档

无独立子目录子组件。上游结果来源见 [../ui_proxy/README.md](../ui_proxy/README.md)，硬件输出见 [../screen/README.md](../screen/README.md)。

## 基线规则

- 上电/初始化输出必须为 0%，只在首帧成功后由 monitor 调 `activate()` 点亮；不得提前点亮或跳过 0% 步骤。
- 默认用户亮度 100%、auto-dim 关闭；开启后 20 s 无有效按键才降到 50%（不超过用户亮度），任意有效按键立即恢复；关闭 auto-dim 立即恢复。
- `HmiMonitor` 负责把 UI 的 `auto_dim_enabled` 与 `InputDriver::isInitialized()` 取与；没有可用输入时必须保持 `auto_dim=false`。`BacklightManager` 自身不探测输入设备。
- 策略状态（用户亮度、是否调光、空闲时间）只在此类维护；monitor 只传结果和同一时钟。不要把策略复制到 UI 或驱动。
- 所有时间参数按同一单调时钟解释；未激活时 `tick()` 不得输出；调光期间用户亮度下调不能把输出提高超过用户亮度。
- 日志和状态迁移是诊断接口，不要通过直接写 PWM 来“修复”策略不一致。

## 使用说明

仅由 `HmiMonitor` 持有和调用；生命周期由 monitor 负责。`UiProxy::run()` 返回的 `brightness_percent`/`auto_dim_enabled` 和 `input_activity` 是策略输入，不直接操作背光。

```cpp
Hmi::BacklightManager backlight(screen);
backlight.initialize();                 // 输出 0%
backlight.activate(now_ms);             // 首帧完成后
backlight.setUserBrightness(80);        // 0..100，>100 钳制
backlight.setAutoDim(true, now_ms);
backlight.noteUserActivity(now_ms);     // 有效按键
backlight.tick(now_ms);                 // 每个调度周期
backlight.shutdown();                   // 输出 0%
```

## 开发方法

### 既定架构

亮度/空闲/调光策略归 `BacklightManager`，首帧和输入可用性门控归 `HmiMonitor`，PWM 输出归 `ScreenDriver`。新增背光行为先改策略状态机与 `Ui::Settings`/`UiRunResult` 契约，不改变职责边界。

### 设计路线

1. 明确新策略的默认值、时间单位、边界和恢复条件，更新头文件常量/注释与 `ui_types.hpp`（若涉及用户设置）。
2. 在 `backlight_manager.cpp` 用纯状态转换实现，所有入口传入 `now_ms`，保持不创建线程、不访问业务数据。
3. 调整 `HmiMonitor` 只在结果到策略之间接线（尤其输入不可用时的禁用规则）；不要复制状态。
4. 用主机/状态推演或 `idf.py build` 验证，再按需要上板观察背光日志；更新本 README 与 [../architecture.md](../architecture.md)。

## 禁止行为

- 禁止在 `BacklightManager` 中直接调用 `display_dev_*`、GPIO/LEDC、LVGL 或读取硬件；禁止创建独立线程/定时器。
- 禁止在 `initialize()` 或首帧成功前点亮背光；禁止输入不可用时允许 auto-dim，禁止忽略 20 s/50%/用户亮度上限语义。
- 禁止绕过 `BacklightManager` 直接写 PWM 或在 UI 中实现第二套调光逻辑；禁止在锁/回调中阻塞等待。
- 禁止把 `setAutoDim(true)` 实现为立即变暗，禁止在恢复时忘记清零 `dimmed` 状态或把用户亮度提升到未请求的值。
