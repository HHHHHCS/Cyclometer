# attitude-ekf 子组件

`Attitude::Ekf::AttitudeEkf` 是姿态估计的纯计算内核：输入带时间戳的陀螺/加速度与标定后的磁测，输出姿态四元数、欧拉角、陀螺零偏、协方差和诊断计数。它不读取硬件、不创建线程、不发布数据。

- 源码：[attitude_ekf.cpp](../../../components/apps/attitude/ekf/attitude_ekf.cpp)
- 契约：[attitude_ekf.h](../../../components/apps/include/attitude/ekf/attitude_ekf.h)
- 详细模型、帧约定与主机测试：[attitude-ekf-architecture.md](attitude-ekf-architecture.md)

## 架构

采用 6 误差状态的多乘性四元数 EKF：名义状态为单位四元数 `q`（body -> world）与三轴陀螺零偏 `b_g`；误差状态为右局部姿态误差 `dtheta`（3）与零偏误差 `db_g`（3），协方差为 6×6。

```text
IMU 样本 ─> updateImu(): 陀螺预测 + 重力方向更新（模长门控、卡方门控）
MAG 样本 ─> updateMagnetometer(): 首个合格样本建立磁北参考，之后归一化场更新
estimate() ─> quaternion / Euler / bias / covariance / std / 计数
```

- 预测：`q <- q * Exp((w - b_g) dt)`，协方差按误差状态转移传播；`dt` 超过 `max_dt_s=0.1` 会被钳制。
- 加速度更新：把比力单位化后与 `R(q)^T [0,0,1]` 比较，先做模长门控，再做 3 维新息卡方门控；观测只作用姿态误差块。
- 磁更新：输入已扣除硬铁并完成安装轴映射的 µT 场；首个合格样本用当前 roll/pitch 和磁场水平分量把 yaw 对齐磁北并记录单位世界参考场，之后做完整三分量归一化场更新，并做模长与卡方门控。
- 更新使用 Joseph 形式协方差并对称化；姿态修正通过右乘 `Exp(dtheta)` 注入，零偏直接累加。
- 返回值：`updateImu()` 对可用样本返回 `true`（即使加速度计测量被门控）；无效输入或首次样本未通过重力初始化返回 `false`。`updateMagnetometer()` 仅在样本被接受时返回 `true`。

## 子组件文档

无独立子目录子组件。模型、门限与主机测试见 [attitude-ekf-architecture.md](attitude-ekf-architecture.md)；上层采样与线程接入见 [attitude.md](attitude.md)。

## 基线规则

- 帧与符号固定为 `body FLU -> world NWU`、四元数 `[w,x,y,z]`、ZYX 欧拉角、`yaw` 相对磁北逆时针、`heading=-yaw` 顺时针；不要单独改变其中一项。
- 所有时间戳使用同一单调微秒时钟；调用方负责时间顺序与串行化。对象内部不加锁，同一实例的 `updateImu()`、`updateMagnetometer()`、`estimate()`、`reset()` 必须由所有者串行调用。
- `valid` 表示滤波器已得到可用姿态；`heading_referenced` 仅表示已有有效 MAG 样本建立磁北参考。`last_accel_accepted`/`last_mag_accepted` 是最近一次更新的接受状态，不是历史累计有效性。
- 保持现有噪声参数、门控与初始化默认值作为基线；任何阈值、坐标系、门限或协方差语义的变更都必须配套主机测试和文档更新。
- `mag_body_from_sensor` 与 `mag_hard_iron_ut` 默认单位阵/零，必须在实物上确认轴映射并完成硬铁标定；本模块不自动估计这些量。
- `attitude_ekf.cpp` 必须保持 `-fno-fast-math`；算法依赖 `std::isfinite` 与 IEEE NaN 传播做门控。
- 本模块只做姿态与陀螺零偏，不做速度/位置惯导、GNSS/INS 组合、磁偏角、软铁标定或在线零偏学习。

## 使用说明

```cpp
Attitude::Ekf::Config cfg; // 按实物板轴/硬铁结果填写磁相关字段
Attitude::Ekf::AttitudeEkf ekf(cfg);
ekf.reset();
const bool usable = ekf.updateImu(timestamp_us, gyro_dps, accel_mps2);
const auto estimate = ekf.estimate();
if (estimate.valid && estimate.heading_referenced) {
    // estimate.heading_deg 为相对磁北的顺时针航向
}
```

- 构造函数可选默认 `Config` 或显式配置；实例不可拷贝，可移动。
- 调用 `updateImu()` 的样本即使返回 `true` 也可能未接受加速度测量；判断可用姿态请读 `estimate().valid`，判断航向是否有磁北参考请读 `heading_referenced`。
- 磁测输入为标定后的传感器轴 µT；调用方必须先完成安装轴映射与硬铁扣除。只应把通过设备就绪、溢出和有效位检查的样本送入。
- `estimate()` 返回按值快照，包含 `attitude_std_deg`、`covariance_diagonal` 与计数。重置会清空估计并重新等待初始化。
- 主机测试命令与覆盖项见 [attitude-ekf-architecture.md](attitude-ekf-architecture.md) 的“验证”节。

## 开发方法

### 既定架构

`AttitudeEkf` 是独立于硬件和线程的纯数学子组件；输入输出只经 `Config`、`Estimate` 和四个公共方法。新滤波策略必须在同一所有权模型下实现，不能把驱动或导航状态带入此层。

### 设计路线

1. 先在 [attitude-ekf-architecture.md](attitude-ekf-architecture.md) 写清数学模型、状态定义、门限和失败语义，再改头文件。
2. 先加纯算法主机测试（`tests/attitude_ekf`）覆盖正常、门控、NaN、reset 与顺序约束；测试通过后再接入 `ImuMonitor`。
3. 若新增配置，提供默认值并说明物理单位与适用条件；保持 `Config` 的默认值与现有行为兼容。
4. 用 `-Wall -Wextra -Wpedantic -Werror` 和 ASan/UBSan 运行主机测试，再做固件构建；最后更新本目录文档、上层文档与 `WORKLOG.md`。

## 禁止行为

- 禁止在 `AttitudeEkf` 内读设备、访问平台时间、记录日志、创建线程或调用发布器；时间戳由调用方传入。
- 禁止假定对象线程安全而并发调用；禁止在未持有所有者互斥锁时共享同一实例。
- 禁止移除或放宽加速度/磁力计模长门控、卡方门控、`isfinite` 检查或 `max_dt_s` 钳制来“改善”输出。
- 禁止把 `heading_referenced` 当作真北有效，禁止把 MAG 航向与导航公开真北航向混用；禁止在此层添加速度/位置/INS、磁偏角或自动硬铁学习。
- 禁止用 `-ffast-math` 编译本翻译单元，禁止改变四元数顺序、body/world 帧或 yaw/heading 符号而不更新全部契约与测试。
