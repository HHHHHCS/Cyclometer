# apps 公共头文件导航

本目录对应源码 [components/apps/include](../../../components/apps/include/)，存放 `apps` 对外公开的 C++ 接口头文件。头文件目录不是独立组件，不包含实现；具体行为以对应组件文档为准。

## 目录导航

- [attitude](attitude/README.md) — `ImuMonitor`、`ImuData` 与 EKF 公共头文件
- [hmi](hmi/README.md) — `HmiMonitor` 公共接口
- [location](location/README.md) — `GNSSMonitor` 公共接口
- [navigation](navigation/README.md) — 导航状态与离线地图服务公共接口
- [ride](ride/README.md) — `OdoTripService`、`RideMetrics` 公共接口

## 相关入口

- [apps 组件文档](../README.md)
- [apps 构建入口](../README.md#使用说明)
- [components/apps/include](../../../components/apps/include/)
