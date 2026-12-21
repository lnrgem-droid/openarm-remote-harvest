# 04　三路 RGB-D 数据同步

[十项总览](../README.md) · [相机服务](scripts/jetson_orbbec_rgbd_service.py) · [录制管理](scripts/jetson_record_manager.py) · [配对逻辑](scripts/episode_sync.py) · [训练数据导出](../05_训练数据导出/README.md)

本目录采用 Jetson 上的采集源码。已在同一份管理器中核对到配对版本 1、同步质量检查、链路追踪与回收站支持。相机服务同时提供写盘进度和成熟度快照，避免用笔记本上的部分旧代码覆盖。

1. 左腕、右腕、胸前三路保存 RGB 和对齐深度。[ROS 桥](ros2_robot/src/robot_bridge/robot_bridge/ros_interface.py)传递源时间戳，[关节记录器](scripts/record_openarm_fast_staging.py)拒绝旧样本。准备阶段明确显示尚缺的数据。
2. 一条示范结束时等关节写入与相机落盘回执。人工结果保存在 `episode.json` 的 `result`，同步结论保存在 `data_quality`。人工成功的示范仍可能需要质量复核。
3. `lerobot/frame-pairs.json` 记录原始关节行及对应的三路相机索引、序号和时间。可裁去首尾未配对行，原始数据保留。中途缺帧或关节时间异常会标记复核，避免拼接不连续片段。
4. [链路追踪](scripts/episode_trace.py)记录发布、桥接、采样、相机和写盘的分段信息。采样器晚醒时回到原时间网格并记录错过的周期。可使用[诊断读取器](scripts/show_sync_diagnostics.py)查看已记录结果。

离线覆盖[同步及导出](tests/verify_episode_sync.py)、[异常回放](tests/verify_trace_replay.py)和[本机传输](tests/verify_transport_trace.py)。模拟测试不依赖真实相机。原系统相机 SDK 的底层追踪改动依赖匹配的外部 SDK 源码。
