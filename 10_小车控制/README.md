# 10　Jetson 小车控制台

[十项总览](../README.md) · [桌面启动逻辑](JetsonPanel/start.sh) · [窗口](JetsonPanel/panel_view.py) · [客户端](JetsonPanel/panel_client.py) · [板端面板逻辑](JetsonPanel/panel_ui.py)

采用 12 月 21 日晚的二合一窗口。旧版底盘、升降两个入口已合并。打开窗口先连接待机，选择行驶、横移或升降会启动真实驱动。

- **底盘** 支持行驶和横移。松开方向键或移出按键后请求回中。反馈挡位错误时拦截行驶请求。失焦、通信超时和 Esc 可触发停车请求。
- **升降** 当前安装配置为单次请求 230 mm、800 rpm。单击发起的动作可能在松开按钮后继续。参数是指令设置，未据此确认机械方向、实际行程、限位或制动效果。
- **切换** 底盘和升降互锁。程序检查驻车、静止和回中，退出升降还检查失能反馈。超时或反馈过旧会取消切换。切换成功后需重新选择模式，程序不会自动开始下一项动作。

[输入转换](rc_panel/rc_input.py)依赖 Jetson 上的 [rc_chassis_control](rc_chassis_control/rc_chassis_control/node.py)。归档保留[板端实际安装参数](installed/config/params.yaml)与[启动文件](installed/launch/rc_chassis_control.launch.py)。实机标定文件和 SSH 信任文件仅由现场环境管理。

已有待机连接、界面和模拟切换记录。本轮未启动车辆，未验证真实制动与升降动作。软件驻车请求无法证明物理驻车已经完成。
