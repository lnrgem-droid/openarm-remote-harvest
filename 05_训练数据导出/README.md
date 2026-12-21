# 05　训练数据导出

[十项总览](../README.md) · [转换脚本](scripts/convert_recording_to_openarm_dataset.py) · [帧配对](scripts/episode_sync.py) · [回放](scripts/play_recorded_rgbd.py)

转换器接收单条示范的 `lerobot/` 目录，读取 16 维关节状态与动作。两种导出都使用原始配对表。输出目录需要是新路径。

```bash
python3 scripts/convert_recording_to_openarm_dataset.py "$EPISODE/lerobot" "$NEW_RGB"
python3 scripts/convert_recording_to_openarm_dataset.py "$EPISODE/lerobot" "$NEW_RGBD" --with-depth
```

默认导出 OpenArmDataset v0.4 的 RGB 数据。三路同步记录加 `--with-depth` 后，在 `aligned_depth/` 下另存 16 位毫米深度 PNG，0 表示无效深度。RGB 与深度使用相同的原始帧索引。旧记录是否支持深度导出取决于源格式。

在已安装对应数据工具的离线环境，可继续执行以下两个独立步骤。

```bash
openarm-dataset-validate "$NEW_RGB"
openarm-dataset-convert "$NEW_RGB" "$NEW_LEROBOT" --format lerobot_v3.0 --fps 30 --state qpos
```

本次离线回放核对了两种 v0.4 导出的配对表、同帧 RGB 与深度像素。未重新转换整批训练集，也未验证下游 LeRobot 训练结果。
