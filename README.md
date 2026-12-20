# h_cyclometer

`h_cyclometer` 是一个基于 `ESP-IDF` 的骑行码表/导航原型工程，目标平台为 `ESP32-S3`。

## 项目状态

这是一个明确处于 `in-process` 状态的项目。

- 当前仍在持续开发和架构演进中
- 模块边界和实现细节可能继续调整
- 某些能力已经可运行，但不代表整体已进入稳定封版阶段
- README 反映的是当前阶段快照，不应替代 `WORKLOG.md` 中的长期事实记录

当前工程重点已经从早期的基础显示 bring-up，逐步转向以下能力的整合与演进：

- GNSS + IMU 数据采集
- 导航状态融合
- ODO/TRIP 持久化
- LVGL 驱动的 HMI 显示
- 存储层与离线地图能力预研

## 当前阶段

根据仓库内 `WORKLOG.md` 的当前快照，项目现阶段的重点是：

- 保持清晰分层：`main -> apps -> bsp`
- 开机自动启动 `GNSS`、`IMU`、`HMI`
- `PowerMonitor` 统一编排充电状态、电池电压监测与开关机/休眠/唤醒状态机
- 保持 `GY-91` 的 `SPI` 通信路径稳定
- 在现有导航状态与骑行指标之上，推进余杭试点区域的离线地图服务与地图包格式

当前已确认的关键事实包括：

- `ST7789` SPI 显示链路已可工作
- `LVGL` 界面已经运行，当前包含 `MAP / SETTINGS / SYSTEM` 页面
- `NavigationStateService` 与 `OdoTripService` 已接入运行链路
- 内部存储已经挂载，`ODO/TRIP` 可持久化
- 下一阶段的主要阻塞不再是存储或基础 UI，而是离线地图包、索引与地标查询路径

## 架构约束

请优先遵守组件文档中的基线规则与禁止行为，入口见 [`docs/README.md`](docs/README.md)。

核心架构规则如下：

- 保持层次清晰：`main -> apps -> bsp`
- `bsp` 结构约束为：
  - `bsp/devices`
  - `bsp/drivers`
  - `bsp/include`
- `bsp/drivers` 保持 C 风格抽象接口
- `apps` 使用 C++，私有实现细节尽量隐藏
- 日志级别优先通过 SDK 配置控制，不要为了临时调试长期改源码

## 目录说明

- `docs/`
  - 组件文档入口，见 [`docs/README.md`](docs/README.md)；当前 apps 文档位于 [`docs/components/`](docs/components/README.md)
- `main/`
  - 程序入口和顶层启动流程
- `components/apps/`
  - 应用层模块，包括 `attitude`、`location`、`navigation`、`ride`、`power_monitor`、`hmi` 等
- `components/bsp/`
  - 板级支持包，负责设备、驱动和硬件抽象
- `components/platform_abstraction/`
  - 日志、时间、同步等平台适配层
- `managed_components/`
  - 由 ESP-IDF 管理的第三方组件，例如 `lvgl`

## 启动流程概览

当前主启动流程位于 `main/main.cpp`：

1. 先做板级初始化，当前包含存储初始化
2. 再启动应用侧的关键模块：
   - `GNSSMonitor`
   - `ImuMonitor`
   - `NavigationStateService`
   - `OdoTripService`
   - `PowerMonitor`
   - `HmiMonitor`
3. 最后进入 supervisor 循环，持续观察运行状态

## 构建环境

本工程依赖 `ESP-IDF` 环境。

在执行下列命令前，请先进入正确的 `ESP-IDF` 环境，例如先执行你本机已有的环境导入脚本。

常用命令：

```bash
idf.py reconfigure
idf.py build
idf.py -p /dev/ttyACM0 flash
```

说明：

- 当前 CLI 场景下，`idf_monitor` 需要交互式 TTY，通常不适合直接在非交互自动流程里使用
- 远程或自动化验证时，优先使用串口日志抓取方式替代

## 关键模块

关键路径可优先从这些位置进入：

- `main/main.cpp`
- `components/apps/hmi/`
- `components/apps/location/`
- `components/apps/navigation/`
- `components/apps/ride/`
- `components/bsp/devices/display/`
- `components/bsp/devices/input/`
- `components/bsp/devices/storage/`
- `components/bsp/drivers/`

## 当前已知问题与待办

当前仍然需要重点推进或确认的事项：

- 决定 `SPI` 默认策略：保留当前自动 fallback，还是直接将交换后的 `MOSI/MISO` 作为默认值
- 落地余杭试点区域离线地图服务与地图包格式
- 将离线道路骨架和地标显示接入当前地图页面
- 为按键流程补充更适合远程验证的低噪声遥测
- 推进真正的电子纸后端，而不是仅停留在当前单色提交兼容层

## 文档

项目文档从 [`docs/README.md`](docs/README.md) 进入。当前先整理 `apps`：入口为 [`docs/components/README.md`](docs/components/README.md)，其下按 `components/apps/` 的一级目录建立同名组件目录。每个组件目录使用具名文档（如 `hmi/hmi.md`、`hmi/hmi-screen.md`）描述组件与子组件，并由组件主文档链接到子组件文档和对应源码目录；`include` 目录不单独生成文档。

组件文档说明架构、子组件、基线规则、使用说明、开发方法（既定架构与设计路线）和禁止行为，是开发前的阅读与约束入口。它不替代源码、构建结果和 `WORKLOG.md`；若文档与源码或 `WORKLOG.md` 不一致，以当前源码和 `WORKLOG.md` 为准，并应同步修正文档。

继续开发时还建议阅读：

- [`WORKLOG.md`](WORKLOG.md)：项目长期记忆与事实记录

如果 README 与 `WORKLOG.md` 出现偏差，请优先以 `WORKLOG.md` 为准，并把 README 视为需要继续维护的在途文档。
