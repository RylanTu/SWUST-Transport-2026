# Jetson 摄像头快速检查工具

桌面文件夹：`Jetson相机检查工具包`。本机入口依赖当前项目与 `tmp/vision-env`，无需临时安装包；不是可直接拷给另一台电脑的独立软件。

## 用户入口

- `打开摄像头画面.lnk`：窗口立即打开，后台自动 SSH 连接。低分辨率快照；只显示画面、按接口分配的用途和 USB 路径。
- `一键快速检查.cmd`：不打开相机，检查连接、相机路径和占用、串口、视觉服务及无线节能。
- `一键检查并采图.cmd`：上述检查加并行采集空闲相机快照，最多三路并行。占用相机不抢占。
- GUI 中可按画面确认夹爪／扫码／三圆，再生成接线建议。不会自动修改正式绑定。
- GUI 暂停正式视觉需要用户明确点击并确认车辆停止；关闭时提示恢复。命令行检查不会启停服务。

## 直接调用（用于后续排查）

工作目录 `E:\Research\SWUST-Transport-2026`，使用 PowerShell 7。

```powershell
.\tmp\vision-env\Scripts\python.exe -X utf8 tools/quick_jetson_camera_check.py
.\tmp\vision-env\Scripts\python.exe -X utf8 tools/quick_jetson_camera_check.py --preview
```

连接共用 `tools/motion_vision_ui.py` 中的 HOST、凭据读取及主机指纹校验。当前地址为 192.168.31.13。不要在报告里打印凭据。

报告和图片在 `output/camera-checks/<时间>/`，包含 `report.json`、`检查结果.txt`，成功取得画面时另有 `camera-N.jpg`。报告中的“用途”只是绑定路径分配，必须看画面才能确认物理相机身份。

远端 helper 自动上传 `/tmp`，命令行结束后清理，不需要部署正式视觉。不读取或修改相机曝光，不发运动指令，不修改绑定、固件或开机配置。临时预览会请求低分辨率 MJPEG 格式，正式服务下次打开相机时重新设置自身格式。

SSH 连接超时为8秒；单路采图子进程超时为8秒，此外有网络、上传、诊断等开销，不能把8秒当成整个在线检查的保证时限。

验证：本地7项工具测试通过；GUI三路卡片构建通过；2026-11-14实际离线调用约8秒返回并落盘报告。Jetson离线时无法验证真实相机画面，不应报告采图已通过。
