# Jetson 正式程序开机自启

将 `SWUST2026.py` 和 `install_jetson_autostart.sh` 放到 `/home/rylantu/vision`。
服务使用 root 权限运行程序，无需开机后输入 sudo 密码，也不显示预览窗口。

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
