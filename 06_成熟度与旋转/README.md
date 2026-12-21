# 06　蘑菇成熟度与右臂旋转采集

[十项总览](../README.md) · [成熟度录像入口](mushroom_photos/start.sh) · [成熟度拍照入口](maturity_stills/start.sh) · [右臂旋转录像入口](left_wrist_video/start.sh)

## 工具一　成熟度采集

| 使用场景 | 笔记本 | Jetson | 主要输出 |
| --- | --- | --- | --- |
| 同一根菌棒换角度拍照 | [六画面页](maturity_stills/index.html)，本地端口 8768 | [拍照与分组](maturity_stills/photos.py) | 仅胸前或三路合拍。每个视角有 RGB、RGB-D 叠加、16 位毫米深度，另存含双臂实测关节的 `joints.json`。 |
| 沿菌架录像，停车标关键帧 | [本地网页](mushroom_photos/local_web.py)，端口 8766 | [录像](mushroom_photos/recording.py)和[关键帧](mushroom_photos/photos.py) | 默认录胸前，可同时录左右腕。保存带时间索引的视频、深度和关节数据，关键帧可追溯到原视频帧。 |

拍照按菌棒编号和组号归档。同一根可以多次拍摄，「下一根」只切换编号。三视角最大时间差为 65 ms，保存视角与关节匹配的上限为 100 ms。拍照和录像共用场景中的相机资源，分别有独立入口。

录像可生成[沿架行程报告](mushroom_photos/visual_route.py)，包含停靠区间、位移和关键帧。[里程计订阅器](mushroom_photos/odom_reader.py)可另存有效的 ROS 里程反馈。图像估算适用于固定胸前相机、沿直线菌架行走的记录，未做导航精度验收。

## 工具二　右臂旋转菌棒录像

源码保留早期目录名 `left_wrist_video`。已核对桌面快捷方式，实际操作是由右臂夹持并旋转菌棒，三个相机共同记录。

1. 笔记本的 [wrist_console.py](left_wrist_video/wrist_console.py)提供端口 8767 的[三路页面](left_wrist_video/index.html)，页面由笔记本加载。
2. Jetson 的 [rgbd_scan.py](left_wrist_video/rgbd_scan.py)负责配对三路 RGB-D 和双臂关节。启动器调用此文件，旧版 `scan.py` 仅作历史对照。
3. 保存关键帧时可填角度。每个关键帧包含三个视角的 RGB 和原始深度、视频帧索引与关节读数。手填角度和机械臂测得的关节角分别存储。
4. 输出包括三路 RGB AVI、逐帧无损压缩深度、`frames.jsonl`、`session.json` 和 `keyframes/`。可用[深度读取器](left_wrist_video/depth_codec.py)按帧取回 16 位数据。

网页中的遥操入口仍依赖第 01 项的服务。旋转由操作者示范，录像程序没有按角度自动旋转机械臂的功能。
