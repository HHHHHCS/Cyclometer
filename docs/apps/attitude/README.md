# attitude 组件

`attitude` 负责 IMU 与可选磁力计的数据采集，并调用姿态 EKF 生成姿态估计。它是 `apps` 内的传感器生产者，不负责位置、速度、GNSS 融合或惯导。

- 源码：[components/apps/attitude](../../../components/apps/attitude/)
- 对外接口：[imu_monitor.h](../../../components/apps/include/attitude/imu_monitor.h)
- 实现：[imu_monitor.cpp](../../../components/apps/attitude/imu_monitor.cpp)
- 公共头文件导航：[include/attitude](../include/attitude/)

## 架构

`Attitude::ImuMonitor` 是采样和线程所有者，`Attitude::Ekf::AttitudeEkf` 是纯姿态估计器。二者通过 `ImuData` 对接：

```text
IMU ~10ms ──> updateImu ─┐
                        ├─(ekf_mutex_)─> AttitudeEkf.estimate ─> ImuData ─> Publisher
MAG ~20ms ──> updateMagnetometer ─┘
```

- `ImuMonitor::Impl` 构造时初始化 `IMU_DEV_0`；初始化成功后再尝试 `MAG_DEV_0`，MAG 失败只告警，不阻断加速度计/陀螺仪姿态链路。
- IMU 工作线程按约 10 ms 周期读取 `imu_dev_read_sample`，调用 `ekf_.updateImu()`，然后复制 EKF 结果与最近一次磁测快照，写入 `latest_data_` 并发布 `ImuData`。读取失败退避 20 ms，日志 5 s 节流。
- MAG 工作线程仅在初始化成功时创建，按约 20 ms 周期读取；只有 `read_ret == 0`、`valid`、`drdy` 且无 `overflow` 才作为有效磁样本调用 `ekf_.updateMagnetometer()`。读取失败退避 50 ms。MAG 线程不直接发布，其最新快照由下一次 IMU 发布带出。
- 两个采样线程共享同一个 `ekf_mutex_`；`latest_data_mutex_` 只保护最新快照。`ImuMonitor::subscribe()` 的回调在 IMU 采样线程中执行。
- `ImuData` 包含：加速度、角速度、原始/µT 磁测、温度、气压及有效位、姿态有效性、`heading_referenced`、roll/pitch/yaw/heading、姿态标准差。坐标系与符号见下文基线。

## 子组件文档

| 子组件 | 文档 | 说明 |
| --- | --- | --- |
| 姿态 EKF | [ekf/README.md](ekf/README.md) | 纯姿态/陀螺零偏估计；模型与接入细节见 [ekf/architecture.md](ekf/architecture.md) |

本目录没有其他独立子组件目录。

## 基线规则

- 姿态使用 `body FLU`（x 前、y 左、z 上）到 `world NWU`（x 磁北、y 西、z 上）；四元数顺序 `[w,x,y,z]`，表示 body -> world；欧拉角为 ZYX。`yaw_deg` 是相对磁北逆时针为正，`heading_deg = -yaw_deg` 归一化到顺时针 `[0,360)`。
- 没有有效 MAG 参考时，roll/pitch 可由重力确定，但 yaw 只是陀螺相对角度，`heading_referenced=false`。即使有 MAG，该航向也只是磁北参考，不是真北，当前不做磁偏角补偿。
- `attitude_valid` 来自 `Estimate::valid`；`mag_used` 表示最近一次有效磁样本被 EKF 接受。不得把 `magnetometer_ready`、`magnetic_valid` 与姿态有效混为一谈。
- 设备初始化、线程生命周期、采样周期、锁和发布线程均以本组件为唯一所有者。`start()` 由单例构造自动触发，析构时先停并 join 线程再释放设备。
- `Config` 中 `mag_body_from_sensor` 默认单位阵、`mag_hard_iron_ut` 默认零。安装轴向与硬铁标定必须在上板前按实物验证并配置；默认值不是已完成标定的声明。
- EKF 仅估计姿态与陀螺零偏，不含速度/位置、GNSS/INS 组合、软铁标定、磁偏角或在线磁偏置。惯导属于 `navigation`，目前未实现。
- `attitude/ekf/attitude_ekf.cpp` 单独以 `-fno-fast-math` 编译；不要移除 `std::isfinite`/NaN 门控，也不要让组件级 `-ffast-math` 覆盖该翻译单元。
- 日志按 `kSampleLogDivider=100` 约每秒一条；读失败日志 5 s 节流。调整诊断请保持低噪声，不用临时源码日志级别替代 SDK 配置。

## 使用说明

`ImuMonitor::instance()` 第一次调用即构造并启动；没有独立的 `start()`/`stop()` 公共 API。

```cpp
auto &imu = Attitude::ImuMonitor::instance();
const auto id = imu.subscribe([](const Attitude::ImuData &data) {
    if (data.attitude_valid) {
        // 使用 data.roll_deg / pitch_deg / heading_deg 等
    }
});
if (auto latest = imu.getLatestData(); latest.has_value()) {
    // latest->heading_referenced 决定 yaw/heading 是否具有磁北参考
}
imu.unsubscribe(id);
```

- `subscribe()` 传入空 `std::function` 会得到 `kInvalidSubscriptionId` (0)；`unsubscribe()` 对未知 id 返回 `false`。
- 回调运行在 IMU 采样线程，必须快速返回；不要在其中做显示、文件 I/O 或等待其他锁。取消订阅不会等待已经进入执行的回调。
- `isRunning()` 只表示 monitor 已启动；采样是否有有效姿态要看 `ImuData::attitude_valid`。`getLatestData()` 在没有首帧样本时返回 `std::nullopt`。
- 磁力计初始化失败时仍可得到 roll/pitch 与陀螺相对 yaw；消费方不得把它当成磁北航向。

## 开发方法

### 既定架构

`ImuMonitor` 管设备/线程/发布，`AttitudeEkf` 管纯数学，MAG 是可选的辅助输入。新增传感器字段沿 `ImuData` 契约传递，算法变化留在 `ekf` 内；不得把硬件访问、GNSS 或导航状态塞进 EKF。

### 设计路线

1. 先明确新增字段的语义、单位、坐标系、有效性和消费方，再扩展公共头文件与 `ImuData`；保持旧字段兼容。
2. 纯滤波/数学改动先在 `attitude/ekf` 内实现，并补充或运行 `tests/attitude_ekf` 主机测试；不要为算法测试引入硬件依赖。
3. 采样或设备策略改动放在 `ImuMonitor` 和 BSP 设备配置中；保持锁内只做短小状态更新、锁外发布，线程退出顺序不变。
4. 用 `idf.py build` 验证固件；涉及航向/安装时按 [ekf/architecture.md](ekf/architecture.md) 的说明核对实物轴与硬铁配置，并更新本目录文档和 `WORKLOG.md`。

## 禁止行为

- 禁止在 `AttitudeEkf` 中访问硬件、创建线程或发布数据；禁止绕开 `ekf_mutex_` 从多个线程并发调用同一 EKF。
- 禁止在 MAG 线程直接发布 `ImuData`、用 MAG 失败阻断 IMU 启动，或让 EKF 在无锁状态下读取共享快照。
- 禁止把 `yaw_deg`/`heading_deg` 当成真北航向，禁止在未验证轴映射与硬铁的情况下宣称磁航向可用。
- 禁止在 `ImuMonitor` 中恢复 GNSS 订阅、互补滤波、旧平面磁校准或惯导任务；禁止为“让数据看起来有效”而放宽加速度/磁力计门控或跳过 `isfinite` 检查。
- 禁止把 `attitude_ekf.cpp` 用快速数学编译，禁止修改坐标系、四元数顺序或 yaw/heading 符号而不更新契约与测试。
