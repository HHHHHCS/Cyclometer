# 姿态 EKF 与惯性导航边界

> 文档导航：[EKF 子组件文档](attitude-ekf.md) · [attitude 组件文档](attitude.md)。本文是 EKF 模型、帧约定与验证的详细说明；当前公开接口与基线规则以 [attitude-ekf.md](attitude-ekf.md) 和源码为准。

## 职责划分

- `Attitude::ImuMonitor` 只管理姿态相关传感器并编排姿态解算：
  - 初始化/释放 IMU 与 AK09918 磁力计；
  - IMU 线程按约 100 Hz 读取加速度计/陀螺仪，调用 EKF；
  - MAG 是可选的辅助传感器，独立线程按约 20 ms 间隔单次测量并喂给 EKF；
  - 以 IMU 频率发布原始比力、角速度、磁测快照和 EKF 姿态。
- `Attitude::Ekf::AttitudeEkf` 只负责姿态与陀螺零偏估计，不读硬件、不发布数据。
- 惯导（INS）属于 `navigation`，不属于 `imu_monitor`。比力二次积分、速度/位置递推、姿态与位置误差状态、GNSS/INS 组合都应由导航层基于 `ImuData` 的原始比力和角速度完成。本次不实现惯导，也不在 `imu_monitor` 内保留惯导任务入口。

## 帧与输出约定

- body：右手 FLU（x 前、y 左、z 上），默认与 IMU 原始轴一致。
- world：右手 NWU（x 磁北、y 西、z 上），静止时重力比力为 `+z`。
- 四元数 `q` 为 body -> world，顺序 `[w, x, y, z]`。
- 欧拉角为 ZYX（yaw * pitch * roll）：`yaw` 是相对磁北逆时针为正；`heading_deg = -yaw_deg` 映射到导航常用的“磁北起顺时针 [0,360)”。
- 没有有效 MAG 时，roll/pitch 由重力确定，yaw 只是陀螺相对角度，`heading_referenced=false`。有 MAG 后是世界磁北参考，不是真北；暂不减磁偏角。

## EKF 模型

- 名义状态：单位四元数 `q`（body -> world）与三轴陀螺零偏 `b_g`。
- 误差状态：右局部姿态误差 `dtheta`（3）与零偏误差 `db_g`（3），协方差 6x6。
- 预测：`q <- q * Exp((w - b_g) dt)`，协方差用 `F = [[I-[w x]dt, -I dt],[0, I]]` 传播，并注入陀螺角随机游走/零偏随机游走噪声。
- 加速度计更新：把比力单位化后与 `R(q)^T [0,0,1]` 比较；先做模长门控（排除明显的非重力加速度），再做 3 维新息卡方门控。观测只作用在姿态误差块。
- 磁力计更新：输入为已做安装轴映射与硬铁扣除的 µT 场矢量（配置项 `mag_body_from_sensor`、`mag_hard_iron_ut`）。首个合格样本用当前 roll/pitch 和磁场水平分量把 yaw 对齐磁北，并记录单位世界参考场；之后做完整三分量归一化场更新，磁干扰由模长和卡方门控拒绝。
- 更新使用 Joseph 形式 `P=(I-KH)P(I-KH)^T+KRK^T` 并对称化，姿态修正通过 `q <- q * Exp(dtheta)` 注入，零偏修正直接累加。
- 为避免 `-ffast-math` 优化掉 NaN 检查，`attitude/ekf/attitude_ekf.cpp` 单独使用 `-fno-fast-math` 编译。

## 接入与线程

- `ImuMonitor::start()` 负责 `imu_dev_init`；`mag_dev_init` 也由其负责，MAG 失败只告警，不阻断 accel/gyro 姿态链路。`stop()` 先停止并 join 两个采样线程，再释放设备。
- 两个采样线程通过 `ekf_mutex_` 串行访问同一个 EKF；发布仍只发生在 IMU 线程。
- `main` 不再单独初始化磁力计。

## 上板前需要确认

- `mag_body_from_sensor` 默认单位阵、`mag_hard_iron_ut` 默认为零：必须按实物 AK09918 与 ICM-42688 的安装轴向关系、硬铁标定结果配置，否则磁航向会有固定偏移或转动方向错误。
- 车体加减速/转弯产生的持续比力与重力无法仅靠模长门控完全区分，可能短时影响 roll/pitch；后续可由导航层提供运动状态或引入 GNSS 辅助。
- 本切片只做姿态估计，不含速度/位置惯导、磁偏角、软铁标定或在线磁偏置估计。

## 验证

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror \
  -Icomponents/apps/include \
  components/apps/attitude/ekf/attitude_ekf.cpp \
  tests/attitude_ekf/attitude_ekf_test.cpp \
  -o /tmp/attitude_ekf_test && /tmp/attitude_ekf_test
```

主机测试覆盖静态初始化/倾斜、gyro yaw 积分、加速度计异常门控、MAG 对齐与转动跟踪、MAG 拉回 yaw 漂移并估计零偏、磁干扰拒绝、硬铁/安装变换、reset/时序保护。固件侧另外以 `idf.py -B /tmp/h_cyclometer_ekf_build build` 验证通过。
