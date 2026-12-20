# hmi/screen 子组件

`Hmi::ScreenDriver` 是 HMI 内唯一直接调用 `display_dev_*` 的适配器，负责面板初始化/释放、分辨率查询、清屏、RGB565 区域呈现和背光百分比输出。它不包含 LVGL、调度或调光策略。

- 源码：[screen_driver.hpp](../../../../components/apps/hmi/screen/screen_driver.hpp)、[screen_driver.cpp](../../../../components/apps/hmi/screen/screen_driver.cpp)

## 架构

```text
HmiMonitor / UiProxy / BacklightManager
        │
        ▼
ScreenDriver.initialize(): display_dev_init(DISPLAY_DEV_0) -> display_dev_get_resolution()
ScreenDriver.present(Rect, pixels): bounds check -> display_dev_draw_bitmap()
ScreenDriver.clear(): display_dev_clear()
ScreenDriver.setBacklightPercent(percent): clamp -> display_dev_set_backlight()
ScreenDriver.shutdown(): display_dev_deinit()
```

- `initialize()` 初始化 `DISPLAY_DEV_0`，查询宽高并拒绝零尺寸；失败时尝试 `display_dev_deinit()` 并保持未初始化。`shutdown()` 幂等并清空宽高。
- `present()` 校验已初始化、像素非空、`x1<x2`、`y1<y2`、右/下边界不超过分辨率，然后调用 `display_dev_draw_bitmap()`；失败日志按 5 s 节流。坐标是半开区间，像素是主机序 RGB565。
- `setBacklightPercent()` 只做 0..100 钳制并转发 `display_dev_set_backlight()`；输出策略（首帧点亮、自动调光）不属于本类。
- 本类没有线程、定时器或内部队列；调用者必须串行调用，当前唯一调用线程是 HMI 调度线程。

## 子组件文档

无独立子目录子组件。上层编排见 [../README.md](../README.md)，背光策略见 [../backlight/README.md](../backlight/README.md)。

## 基线规则

- `ScreenDriver` 是 HMI 内唯一 `display_dev_*` 调用点；所有显示能力都必须经它转发。
- 保留半开区间坐标、主机序 RGB565 和边界校验；不要在此做 LVGL 色彩转换、字节交换或单色量化，BSP 负责面板传输细节。
- `initialize()` 失败必须返回 `false` 并保持可安全析构；`shutdown()` 必须幂等。`present()` 失败返回 `false`，不要吞掉错误或假装成功。
- 背光只接受百分比；>100 钳制为 100。初始化和调光时序由 `BacklightManager` 决定，本类不得默认点亮。
- 不缓存整帧、不创建线程、不依赖 LVGL 类型；调用者生命周期必须覆盖显示设备。

## 使用说明

只应由 `HmiMonitor` 启动时 `initialize()`/`clear()`、由 `UiProxy` 的 `Platform::present()` 调 `present()`、由 `BacklightManager` 调 `setBacklightPercent()`。不要在其它 HMI 子组件直接包含 `display.h` 或调用 BSP 显示 API。

```cpp
Hmi::ScreenDriver screen;
if (!screen.initialize()) { /* 启动失败，回滚 */ }
const uint16_t w = screen.width();
const uint16_t h = screen.height();
Hmi::Ui::Rect r{0, 0, w, h}; // 半开区间
// screen.present(r, host_order_rgb565_pixels);
screen.clear();
screen.setBacklightPercent(0);
screen.shutdown();
```

## 开发方法

### 既定架构

`ScreenDriver` 是 HMI 到 BSP 显示公共接口的薄适配层；LVGL 在 `ui/lvgl`，显示策略在 monitor/backlight。新增显示能力时先确认 BSP 已提供公共 API，再在本类加最小转发与校验。

### 设计路线

1. 先在 BSP 的公共 `display.h` 定义能力与返回码，不在 HMI 私有代码里直接包含驱动内部头。
2. 在 `ScreenDriver` 增加校验、转发和一致的结果/日志；保持不引入 LVGL 或策略状态。
3. 更新 `Ui::Platform`/`UiProxy` 或 `BacklightManager` 的调用方，确保只有一个调度线程访问设备。
4. 执行 `idf.py build` 与面板相关验证，更新本 README 和 [../architecture.md](../architecture.md)（如涉及显示传输/时序）。

## 禁止行为

- 禁止在 `ScreenDriver` 之外（尤其 `UiProxy`、`LvglUi`、`HmiMonitor`）直接调用 `display_dev_*`。
- 禁止在本类调用 LVGL、创建线程/定时器、做自动调光/首帧策略或访问输入设备。
- 禁止绕过边界/空指针校验，禁止把非法区域或未初始化时的调用伪装成成功；禁止在未确认传输结果时报告成功。
- 禁止在初始化前默认点亮背光，禁止修改半开区间约定、像素字节序或在 HMI 层重复 BSP 的色彩/传输处理。
