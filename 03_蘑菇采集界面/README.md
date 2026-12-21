# 03　最新蘑菇采集界面

[十项总览](../README.md) · [笔记本控制台源码](scripts/mushroom_collection_console.py) · [手动对齐提示](scripts/manual_left_alignment.py) · [离线测试](tests/test_mushroom_collection_console.py)

![采集台模拟界面，无现场图像](console-preview.png)

使用 12 月 21 日晚的笔记本版本。上图为模拟窗口，示例计数和运行状态没有现场含义。控件与实际录制服务分别运行在笔记本、Jetson。

| 操作 | 任务标识 | 保存目录 |
| --- | --- | --- |
| 左臂采摘一朵 | `LEFT_PICK_ONE` | `episodes/left_pick/` |
| 右臂拉出菌棒 | `RIGHT_PULL_LOG` | `episodes/right_pull/` |
| 右臂推回菌棒 | `RIGHT_PUSH_LOG` | `episodes/right_push/` |

- 右拉和右推分别显示编号、统计、目录和开录按钮。发起录制后锁定开始按钮，等三路相机与关节数据就绪后提示可以开始动作。
- 胸前、左腕、右腕等比例显示完整画面，保留左腕目标框、帧率与延迟。放大预览不改变录制分辨率。
- 结果分为成功并保存、失败并保存、失败并删除。最后一项要求服务支持丢弃，确认停止写入后才移入本批次回收站。
- 移除两个主动保持左臂及夹爪的命令入口，保留已有保持的解除、回位停止、对齐停止及控制器故障保持。

同步源码时将 `OPENARM_TELEOP_ROOT` 对应到遥操工程，配套使用[板端录制管理器](../04_RGBD同步/scripts/jetson_record_manager.py)。仅有新版界面无法补齐旧服务缺失的功能。
