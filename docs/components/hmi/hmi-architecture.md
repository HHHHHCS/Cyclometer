# HMI 架构（RGB565 黑白高对比 LVGL）

> 文档导航：[HMI 组件文档](hmi.md)。本文保留 HMI 的分层理由、数据流和扩展约束等详细设计；当前接口、页面名称与基线规则以 [hmi.md](hmi.md) 和源码为准。

## 旧实现的问题

- `LvglProxy` 自己创建渲染/输入两个线程，并在同一个类里直接调用
  `display_dev_*`、`input_dev_*`、LVGL 和业务服务，生命周期与线程边界混乱。
- flush 回调把 LVGL 的 RGB565 按亮度阈值硬量化成黑白 1bpp，再走
  `display_dev_submit_mono_region`，灰度、抗锯齿和所有颜色信息全部丢失。
- 每帧重新格式化全部文字，只依赖小号默认字体，没有面向强光环境的对比度与
  信息层级设计，刷新开销大、观感差。
- 背光在上电时直接拉高 GPIO，面板还没有完整首帧就会亮，容易看到花屏。

## 分层与职责

| 层 | 位置 | 职责 |
| --- | --- | --- |
| 屏幕驱动 | `hmi/screen` (`Hmi::ScreenDriver`) | HMI 内唯一调用 `display_dev_*` 的类：初始化/释放、分辨率、清屏、RGB565 区域呈现、背光 PWM 百分设置。`present` 校验半开区间边界，转发 `display_dev_draw_bitmap(DISPLAY_DEV_0, x1, y1, x2, y2, pixels)`，失败日志 5s 节流。不包含 LVGL 或单色路径。 |
| 输入驱动 | `hmi/input` (`Hmi::InputDriver`) | 唯一调用 `input_dev_*` 的类。`initialize` 为 best-effort；`read` 每次取一个 `InputKeyEvent` 并映射为 `Ui::InputEvent`（Key0..Key5，ShortPress/LongPress/Press 保留），无事件/错误/None 返回 false。输入缺失不阻止渲染。 |
| 背光策略 | `hmi/backlight` (`Hmi::BacklightManager`) | 成对持有 `ScreenDriver` 引用；管理用户亮度、auto-dim、空闲计时、恢复/调光状态与 tick，日志节流。仅当 `InputDriver` 可用时 monitor 才让 auto-dim 生效。 |
| UI 适配层 | `hmi/ui_proxy` (`Hmi::UiProxy`) | 实现 `Ui::Platform`，拥有 `std::unique_ptr<Ui::View>`（`make_unique<Ui::LvglUi>()`），不创建线程。内部用 `std::shared_ptr<UiStore>` 保存导航/骑行最新值、设置、轨迹点和秒表；订阅回调仅捕获 `std::weak_ptr<UiStore>`。订阅 `NavigationStateService` / `OdoTripService` 也在 proxy 内完成。 |
| LVGL UI | `hmi/ui/**` | `ui_types.hpp` 是固定契约；`LvglUi` 负责 LVGL 对象、黑白高对比样式/字体/页面、绘制与 `handleInput` 返回 `Command`。flush 回调调用 `platform.present`，大缓冲用 `platform.allocateBuffer/freeBuffer`，道路 overlay 用 `platform.fetchMapOverlay`。 |
| 编排 | `hmi/hmi_monitor.cpp` (`Hmi::HmiMonitor::Impl`) | 拥有 Screen/Input/Backlight/UiProxy 和唯一调度线程。对 UI 只调用 `UiProxy::start/stop/run`，不访问 View，不转发业务数据。 |
| BSP | `components/bsp/.../display`, `st7789` | 面板 RGB565 DMA 行/块在释放缓冲前等待 completion semaphore；新增公共 `display_dev_set_backlight(percent)`。ST7789 背光使用 LEDC `LEDC_TIMER_1`/`LEDC_CHANNEL_1`、低速模式、5kHz、8-bit，初始化占空比 0。蜂鸣器仍占用 timer 0 / channel 0。 |

## 黑白高对比主题与可见性

- UI 采用黑白双色高对比主题（白底黑字，选中/强调区域可反白），优先保证
  TFT 在环境反射和强日照下的可读性：户外环境光会抬高彩色面板的黑位并冲淡
  颜色差异，低对比配色在阳光下难以辨认；黑白两色提供最大的亮度对比，在
  阴天、室内等较暗环境同样保持清晰。
- 该主题**不依赖颜色编码**：状态、选中/未选中、告警等通过形状、边框、反白、
  图标轮廓和文字标签等非颜色线索区分，避免色觉差异、颜色失真或强光下颜色
  不可辨造成信息丢失。
- 界面仍通过 LVGL 的 RGB565 路径输出，只是配色限定为黑白及抗锯齿灰度；这与
  旧实现把整帧硬阈值量化成 1bpp 的路径不同。
- 默认策略面向日光可见性：用户亮度 **100%**、auto-dim 默认 **OFF**；用户可在
  CONTROL 页显式开启 auto-dim，开启后 20s 无有效按键降至 **50%**（不超过当前
  用户亮度），任意有效按键立即恢复当前用户亮度（默认 100%）。输入驱动不可用时强制
  禁用 auto-dim。

## 数据流

```
NavigationStateService ─┐                          ┌─ allocateBuffer / present
Ride::OdoTripService ───┴─订阅(proxy)─> UiStore ──> Ui::Model ──> LvglUi::update
                                                   ↑                │
InputDriver::read ─> Ui::InputEvent ─> LvglUi::handleInput ─> optional<Command>
                                                   │                │
                                                   └──── applyCommand (设置/秒表/日志)
```

`UiProxy::run()`：

1. 最多取出 8 个输入事件，逐个 `view.handleInput`，把返回的非空 `Command` 应用到
   `UiStore`（旧 CycleBrightness 的 `40→60→80→100→40`、竖屏编辑的
   SetBrightness、ToggleAutoDim、ToggleOrientation、ToggleTimer、ResetTimer），每条写
   `PLATFORM_LOGI("hmi_proxy", "command=<name> value=<before>-><after>")`。
2. `store.buildModel()` 后在锁外调用 `view.update(model)`；flush 沿
   `Platform::present -> ScreenDriver::present -> display_dev_draw_bitmap` 输出真正的
   主机序 RGB565（ST7789 驱动逐行字节交换），不再量化成 1bpp。黑白主题仍使用
   RGB565 像素格式，以保留文字/图形的抗锯齿灰度与完整亮度层次。
3. 返回 `UiRunResult{ok, input_activity, settings.brightness_percent, settings.auto_dim}`。

Model 映射要点：`gnss_valid=nav.has_gnss`、`position_valid=nav.position_valid`、
`heading_valid=nav.heading_valid`、`clock_valid=nav.clock_valid`、
`altitude_valid=nav.has_gnss && fix==FIX_3D`；`ride_valid` 为收到过 RideMetrics；
`moving` 优先取 ride，否则取 nav。轨迹仅在 `position_valid`、坐标有限且非
(0,0) 时追加，相邻点距离至少 1.5m，最多 256 点，超出丢最旧点。

秒表使用 `steady_clock` 的 `start/pause_tp/paused_total`：暂停时只累计到
`pause_tp`，暂停期间不增长；恢复把本次暂停时长累加到 `paused_total`，不计入
`elapsed_seconds`；ResetTimer 把起点设为当前时间、暂停累计清零、回到运行态。

地图 overlay：`fetchMapOverlay` 先经 `OfflineMapService::evaluateViewport`
构造并映射视口请求。`request.position_valid == false`（或宽高为 0）直接返回空
overlay；`heading_up = request.heading_up && settings.orientation == HeadingUp &&
heading_valid`；仅当响应为 READY、格式为 `BITMAP_1BPP_VIEW`、尺寸非零且 payload
长度足够时返回 `state=1`，否则 `state=0` 且 pixels 为空。有效 overlay 同时设置
`overlay.heading_up = (response.orientation_mode == HEADING_UP)`，UI 必须以此实际
旋转结果为准（服务可能按自身规则回退到 `NORTH_UP`），不能仅凭请求的
`heading_up` 自行推断。

缓冲区：`allocateBuffer` 优先 `heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM |
MALLOC_CAP_8BIT)`，失败回退 `MALLOC_CAP_8BIT`；`freeBuffer` 使用 `heap_caps_free`。

`UiStore` 生命周期：`UiProxy::Impl` 持有 `std::shared_ptr<UiStore> store_`。每次
`start()` 新建 store，订阅回调只捕获 `std::weak_ptr<UiStore>`，调用前 `lock()`；
`run()` 在 `running_` 为真后拷贝局部 `shared_ptr`，空则直接失败返回。
`stop()` 顺序为 `running_=false` → 退订 → `view.shutdown` → `store_.reset()` →
清空依赖；`run()` 每次只用局部 shared 指针访问 store，不保留跨帧指针。

订阅安全的依据：`Publisher::publish` 可能复制回调后在锁外执行，而 `unsubscribe`
不等待在途回调。旧回调只持有旧 store 的 `weak_ptr`，不会访问 `Impl`；若回调已
`lock()`，它持有的局部 `shared_ptr` 会保证旧 store 活到回调返回；若 `lock()` 发
生在 `store_.reset()` 之后则得到空指针并直接返回。重新 `start()` 的 store 是新
对象，旧回调的 weak_ptr 无法锁定新 store，因此不会污染新会话，也不会访问已销毁
的 `Impl`。

## 生命周期与调度

启动顺序（`HmiMonitor::Impl` 构造时自动尝试）：

1. `ScreenDriver::initialize()`（`display_dev_init` + 取分辨率）
2. `BacklightManager::initialize()`（强制 PWM 0%，默认用户亮度 100%、auto-dim 关）
3. `InputDriver::initialize()`（best-effort；失败告警并禁用自动调光）
4. `ScreenDriver::clear()`（黑屏清屏）
5. `UiProxy::start(screen, input, width, height)`（`LvglUi::initialize`，然后订阅服务并取一次最新数据）
6. `esp_pthread_set_cfg`：stack 24576、name `hmi_monitor`、inherit false
7. 创建并启动唯一调度线程

任意步骤失败按“回滚/停止顺序”清理：`UiProxy::stop`（退订 + `view.shutdown`）→
`InputDriver::shutdown` → `BacklightManager::shutdown`（同时把 PWM 设 0）→
`ScreenDriver::shutdown`。析构先请求停止并 join 调度线程，再按上述顺序释放。
`isRunning()` 反映启动/线程状态。公共 `HmiMonitor::instance()/isRunning()` 不变。

调度线程用 `mutex + condition_variable` 每 20ms 调一次 `ui_proxy_.run()`，停止时
`notify_all` 唤醒并快速 join。对每个成功结果：首帧先 `backlight.activate(now)`，
随后 `setUserBrightness(result.brightness_percent)`；再以
`effective_auto_dim = result.auto_dim_enabled && input_.isInitialized()` 调用
`setAutoDim(effective_auto_dim, now)`；有 `input_activity` 时
`noteUserActivity(now)`；最后 `tick(now)`。运行失败日志 5s 节流。monitor 不调用
任何 View/UI 方法（`run/start/stop` 除外），也不订阅业务服务。

## 背光策略

- 默认用户亮度 **100%**（高亮日光优先），竖屏编辑在可选集合 `{40, 60, 80, 100}`
  中按左右键限幅选择并一次性提交；旧 CycleBrightness 仍保留循环语义；输出钳制 0..100。
- 设置中的 auto-dim 默认 **OFF**；用户在 CONTROL 页开启且
  `InputDriver::initialize()` 成功时才有效。任意有效按键事件
  （Press/ShortPress/LongPress）刷新空闲计时；20s 无输入后降至 **50%**，但不
  超过当前用户亮度。
- 输入驱动初始化失败时，monitor 把有效 auto-dim 强制为 false 并记录 “auto-dim
  disabled”。调度线程仍每帧调用 `tick(now)`，但 `BacklightManager` 的
  `auto_dim_enabled_=false`，因此 `tick()` 不会进入调光状态；背光保持用户亮度，
  避免屏幕变暗后无法用按键恢复。
- 任意有效按键立即恢复用户亮度（默认 100%）；关闭 auto-dim 立即恢复并保持；
  重新开启会从当前时刻重新计空闲，不会立刻变暗。
- `initialize()` 设 0，`activate(now)`（首个完整帧后）才点亮；`shutdown()`/ST7789
  `deinit` 都先占空比 0。调光/恢复日志 1s 节流。
- ST7789 上电序列只保留 XL9555 的 SLCD_PWR(P1.3) 和复位 P0.6 语义（旧文档网表
  警告保留在源码注释）；背光不再用 `gpio_set_level` 直接拉高。LEDC 初始化占空比
  0，5kHz、8-bit，占空比按百分比 `(percent*255+50)/100` 映射并 clamp 100。

## 显示传输、DMA 完成同步与 SPI 总线

- ST7789 面板保持正常显示极性、关闭硬件反色（`esp_lcd_panel_invert_color(..., false)`）：
  HMI 的 paper 白是 RGB565 `0xFFFF`、ink 黑是 `0x0000`，面板必须把前者显示为白底、
  后者显示为黑字/黑块。不要把该调用改成 `true`，否则整屏成为负像（黑底白字）。
- 竖屏默认使用 `ST7789_WIDTH=240`、`ST7789_HEIGHT=320`，由 `ST7789_SWAP_XY`、
  `ST7789_MIRROR_X`、`ST7789_MIRROR_Y` 三个编译宏选择安装方向；改动后必须上板确认
  首屏方向，因为不同面板安装方向和 MADCTL 组合不能只靠主机预览验证。
- `esp_lcd_panel_io_tx_color()` / `esp_lcd_panel_draw_bitmap()` 只负责把颜色传输
  入队，函数返回时 DMA 仍可能读取行缓冲。`st7789.c` 在创建 panel IO 后用
  `StaticSemaphore_t` + `xSemaphoreCreateBinaryStatic()` 创建完成信号量，并调用
  `esp_lcd_panel_io_register_event_callbacks()` 注册 `on_color_trans_done`。
  回调运行在 SPI 完成中断上下文，只执行 `xSemaphoreGiveFromISR()`；不动态分配、
  不打日志、不访问 panel 或 SPI 总线。
- 三条绘制路径（RGB565 `draw_bitmap`、`clear/fill` 以及 mono region）都经
  `st7789SubmitColorAndWait()`：每次 `esp_lcd_panel_draw_bitmap()` 入队前先 drain
  旧完成信号，入队后以 1000ms 超时 `xSemaphoreTake()` 等待该行/最后 chunk 的完成
  回调；只有确认完成才释放或复用行缓冲。`st7789_panel_fill` 的每个 20 行 chunk
 同样逐块等待。
- 超时或入队失败会 latch `dma_fault` / `dma_in_flight`：不释放可能仍被 DMA 使用的
  行缓冲（有意保留），后续绘制直接返回错误且不再入队，避免 use-after-free 或
  覆盖在途数据。`panel_deinit` 正常情况下已无在途事务；异常路径会再做一次有界
  等待，仍无法确认完成则推迟释放 panel/IO/SPI handle 并报错（宁可泄漏也不销毁
  DMA 仍可能访问的对象）。
- 发生 deferred deinit 后，同进程再次调用 `st7789_panel_init()` 会在打开 XL9555 /
  覆盖 handle 或信号量之前检测 `dma_fault`/`dma_in_flight`/残留 handle，记录
  “prior DMA transaction unresolved; re-init refused until hardware reset” 并
  返回错误；该状态必须通过硬件复位清除，避免旧 completion token 污染新会话。
- SPI 总线所有权：只有 `spi_bus_initialize(ST7789_SPI_HOST, ...)` 返回 `ESP_OK`
  才置 `spi_bus_owned=1`；返回 `ESP_ERR_INVALID_STATE` 表示外部已经初始化，保持
  `spi_bus_owned=0`，不会释放别人的总线。`panel_deinit` 在删除 panel 与 panel IO
  之后，仅当 owns 时才调用 `spi_bus_free(ST7789_SPI_HOST)`，失败仅告警。
- `display.h` 中的 `display_dev_render_text` 与 `display_dev_commit` 保留为 legacy
  兼容入口：前者不渲染文字，后者在 RGB565 路径中不产生面板传输。

## 如何扩展

### 新页面

1. 在 `hmi/ui/**` 新建/扩展页面对象（`lv_obj_t*` 树），复用现有黑白高对比样式
   token、字体与
   `LvglUi` 的脏检查/增量更新方式，避免每帧重建控件或重排全部文字。
2. 在 `LvglUi::initialize` 创建页面（可先 `lv_obj_add_flag(..., LV_OBJ_FLAG_HIDDEN)`），
   在输入路由切页时只切显示标志/刷新内容。
3. 页面所需的只读数据放进 `Ui::Model`（固定契约）；若只是派生显示文本，在页面内
   根据 Model 缓存生成，不要新增显示服务或线程。
4. 页面若需要改变系统状态，不要直接改 `Ui::Settings` 或调用屏幕/背光；让
   `handleInput` 返回新的 `Ui::CommandType`。

### 新命令

1. 在 `ui/ui_types.hpp` 的 `CommandType` 增加枚举；`LvglUi::handleInput` 在对应
   按键/页面动作下返回 `Ui::Command{type}`。
2. 在 `UiProxy::Impl::applyCommand` 添加分支，通过 `UiStore` 的加锁方法修改状态，
   并写 `PLATFORM_LOGI("hmi_proxy", "command=<Name> value=<before>-><after>")`。
3. 若涉及新设置项：扩展 `Ui::Settings` 及 Model 构建（`UiStore::buildModel`），
   并让 `UiRunResult`/`UiProxy::run` 继续返回需要的字段；monitor 只消费
   `UiRunResult`，不直接接触业务数据。
4. 背光或新硬件动作应新增驱动方法/策略方法，保持 monitor 编排、driver 直连设备。

## 验证

在已导入 ESP-IDF 环境的工程根目录执行：

```bash
idf.py -B build_hmi_refactor build
```

- 不烧录；`build_hmi_refactor` 与默认 `build` 隔离。
- 检查构建日志无 error；`CONFIG_LV_COLOR_DEPTH_16=y`、`CONFIG_LV_COLOR_16_SWAP`
  未开启、`CONFIG_LV_MEM_SIZE_KILOBYTES=64`、Montserrat 12/14/16/18/20/24/40 为 y。
- 运行时可见日志：`hmi_screen` 分辨率与背光 PWM ready、`hmi_backlight` 初始化
  output=0%、首帧后 activated、`hmi_proxy` 的 command 前后值、`hmi_monitor` 启停。
  默认时序应为：上电暗屏 → 首帧完成 → 背光到 100% → 默认不自动调光。若用户在
  CONTROL 开启 auto-dim 且输入可用：20s 无按键降到 50% → 按键立即回到 100%。
- 可离线检查：`UiProxy::run` 每次最多 8 个事件；暂停期间 `elapsed_seconds` 不变，
  恢复后不包含暂停时长；`present` 使用 RGB565 且 `ScreenDriver` 是 HMI 中唯一
  `display_dev_*` 调用方（`grep -R display_dev_ components/apps/hmi` 仅
  `screen/screen_driver.cpp`）。
- DMA 同步实现的静态检查点：`st7789.c` 中所有 `esp_lcd_panel_draw_bitmap` 调用
  仅位于 `st7789SubmitColorAndWait()`；其后必须 `xSemaphoreTake` 成功才返回
  `ST7789_DMA_OK`；`st7789ColorTransDoneCallback` 内仅调用
  `xSemaphoreGiveFromISR`；仅 `spi_bus_owned` 为真时才调用 `spi_bus_free`。

## 已知边界

- 输入驱动初始化失败按设计降级为仅显示（无按键）；monitor 将有效 auto-dim 强制
  为 false，因此不会触发空闲调光，屏幕保持用户亮度（默认 100%）可读。
- 地图服务契约限制：`OfflineMapService` 当前的 tile→viewport 投影与 UI 轨迹的
  自适应缩放并未共享同一世界窗口/比例尺，overlay 只是服务返回的视口道路位图；
  HMI 不能宣称轨迹与道路已经配准。HMI 只遵循 `response.orientation_mode` 并在
  有效 overlay 中回传 `overlay.heading_up`，由 UI 按实际旋转结果绘制。
- 若 UI 预览/实机需要在切换事件回调之外重绘，仍由同一个 20ms 调度线程驱动，不
  新增线程。
