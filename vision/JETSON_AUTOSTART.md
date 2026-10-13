# Jetson 正式程序开机自启

将 `SWUST2026.py` 和 `install_jetson_autostart.sh` 放到 `/home/rylantu/vision`。
服务使用 root 权限运行程序，无需开机后输入 sudo 密码，也不显示预览窗口。
通过 sudo 安装时，HOME 使用安装用户的家目录，以便加载该用户安装的 pyzbar 等 Python 依赖。USB 设备节点明确使用 V4L2，CSI 使用 Argus GStreamer。

在 Jetson 上执行：

```bash
cd /home/rylantu/vision
sed -i 's/\r$//' install_jetson_autostart.sh
sudo bash install_jetson_autostart.sh /usr/bin/python3
```

安装会更新已有的 `swust-vision.service` 并重启它，不会创建第二个服务。
先退出手动运行的 `SWUST2026.py` 和摄像头测试程序，避免重复占用串口、摄像头。
默认解释器是 `/usr/bin/python3`；需要使用其他 Python 时，将最后一个参数换成其绝对路径。
该解释器必须安装正式程序所需依赖。

检查运行状态、开机自启和日志：

```bash
systemctl status swust-vision.service --no-pager -l
systemctl is-enabled swust-vision.service
sudo journalctl -u swust-vision.service -n 50 --no-pager
sudo journalctl -u swust-vision.service -f
```

`active (running)` 表示进程正在运行，`enabled` 表示已设置开机自启。
如果日志反复出现报错，服务可能在每两秒自动重启，需要根据日志排查。
进程运行并不代表摄像头识别和机械动作已经验证成功。

更新 `SWUST2026.py` 后重启：

```bash
sudo systemctl restart swust-vision.service
```

独立测试前停止服务，测试结束后启动：

```bash
sudo systemctl stop swust-vision.service
sudo systemctl start swust-vision.service
```

取消开机自启并停止程序：

```bash
sudo systemctl disable --now swust-vision.service
```


IMX219 实机修正：CSI 相机不能用普通 V4L2 彩色读取，否则曾实际返回3264×2464纯绿图。使用相机选择符 `csi:0`，通过Argus ISP转换BGR。服务配置 `SWUST_COLOR_CAMERA_MATERIAL=csi:0`、`SWUST_COLOR_CAMERA_RING=csi:0`；QR仍默认使用USB `/dev/video1`。部署目录与服务的ExecStart/WorkingDirectory统一为 `/home/rylantu/vision`，标定文件也使用此目录。

2026-09-16 联调已部署 `/etc/systemd/system/swust-vision.service.d/20-swust-csi.conf`，原脚本备份在Jetson的 `vision/backups/csi-fix-20260916-174042`。真实连续颜色识别通过（红1，覆盖率约77%），CSI640×480和1920×1080读取通过；没有验证抓取动作或主控收发。日志当时未收到STM32指令，需继续核对串口。

在Jetson桌面测试IMX219：先 `sudo systemctl stop swust-vision.service`，再 `bash /home/rylantu/vision/test_imx219.sh`。退出测试后执行 `sudo systemctl start swust-vision.service`。单纯SSH终端不显示OpenCV窗口。
