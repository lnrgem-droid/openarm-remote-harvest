# 01　双臂遥操

[十项总览](../README.md) · [独立面板](openarm_teleop_panel.py) · [启停协调](host/scripts/teleop_lifecycle.py) · [启动脚本](host/scripts/run_bimanual_remote_feedback.sh)

采集台与独立遥操面板共用启停程序。打开界面先读取状态，启动请求另行确认。两窗口共享控制流程，停止请求可以中断等待中的启动。关闭窗口不会停止遥操。

| 环节 | 变更与源码 |
| --- | --- |
| 启动 | [启动协调器](host/scripts/start_teleop_from_console.py)核对旧会话、录制状态、路由、CAN 和逐台电机反馈。环境或导入异常时保留现场驱动，避免用笔记本旧版本覆盖板端。 |
| 跟随 | 现场工作流以 250 Hz 发送动作，控制器配置 500 Hz。接收端按到包时间检查新鲜度。时钟跳变时丢弃不可信动作，清空队列后重新校准。保留现场 100 ms 新鲜度检查和 300 ms 看门狗。 |
| 停止 | [进程身份核对](host/scripts/teleop_owners.py)包含可选的右臂补偿节点。正在录制时先尝试中止保存，保留保存失败提示。两端分别核验失能回执，未能确认的一端继续显示待核验。 |
| 回位 | [从臂运行模块](jetson/remote_teleop_runtime/collection_motion.py)包含采集回位和标定回位。主从目标、实测位置与夹爪交接条件见[初始位表](../02_初始位/README.md)。 |

## 版本选择

`host/` 保存遥操分支与笔记本后续开发源码。另保留[已安装的主臂网关](installed_leader/leader.py)供差异核对。两者并非逐字相同。独立面板和测试分别来自部署目录与开发目录。

`jetson/` 保留从臂发布目录的实际 Python 模块、看门狗、协议、启动文件和配置。涉及右 J7 时应配套查看[新版 C++ 控制器](../09_右臂J7与动态重力补偿/openarm_gravity_pd_control/src/arm_controller.cpp)。笔记本端旧的从臂默认配置不能替代它。启停按钮成功返回也不能替代每台电机的实际反馈。
