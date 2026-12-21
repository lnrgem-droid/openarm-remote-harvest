# 07　三相机标定与补测

[十项总览](../README.md) · [桌面采集入口](calibration_capture/desktop_gui.py) · [补测入口](open_workbench.py) · [板端工作台](calibration_followup/workbench.py)

本次归档覆盖三相机标定采集、关节反馈匹配、补测工作台和标定姿态复查。

| 环节 | 代码和记录 |
| --- | --- |
| 基础采集 | [相机读取](calibration_capture/camera.py)和[关节订阅](calibration_capture/ros_reader.py)分别取得左腕、胸前、右腕的 RGB、对齐深度和双臂实测关节。[采集器](calibration_capture/collect.py)按停稳姿态保存。 |
| 板型与尺寸 | [示例配置](calibration_capture/config.json)为 CC300-20-15 标定板、14 × 9 格、DICT_5X5_100，标称格长 20 mm，标记长 15 mm。设备序列号已替换。 |
| 补测 | [网页](calibration_followup/web/index.html)、[样本校验](calibration_followup/capture/sample_validation.py)、[跟踪记录](calibration_followup/tracking.py)和[结果存储](calibration_followup/workbench_store.py)保留补拍流程。 |
| 标定参考位 | [工作台姿态控制](calibration_followup/pose_control.py)与[从臂标定回位](../01_双臂遥操/jetson/remote_teleop_runtime/calibration_return.py)配套。该接口可能触发实际动作。 |

本目录提供采集与复核程序。相机内外参、标定图像、工作台实测姿态和标定完成度属于具体设备与会话，不能从示例配置推断。
