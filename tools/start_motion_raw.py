"""安装并启动Jetson被动运动记录器；不写串口、不启动运动或相机。"""
import argparse
import getpass
import json
import sys
from pathlib import Path

import paramiko
from deploy_dual_camera_calibration import Pinned

ROOT = Path(__file__).resolve().parents[1]
REMOTE = "/home/rylantu/vision"


def start(host, password, autostart=False):
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(Pinned())
    client.connect(host, username="rylantu", password=password, timeout=8,
                   auth_timeout=8, banner_timeout=8, allow_agent=False, look_for_keys=False)

    def command(text, sudo=False):
        incoming, outgoing, errors = client.exec_command(
            ("sudo -S -p '' " if sudo else "") + text, timeout=25)
        if sudo:
            incoming.write(password + "\n")
            incoming.flush()
        # 输出规模有限；先读取，避免等待退出码时填满channel窗口。
        output = outgoing.read().decode("utf8", "replace")
        error = errors.read().decode("utf8", "replace")
        if outgoing.channel.recv_exit_status():
            raise RuntimeError(error or output or text)
        return output

    try:
        command("mkdir -p " + REMOTE)
        with client.open_sftp() as sftp:
            sftp.put(str(ROOT / "tools/record_motion_raw.py"), REMOTE + "/record_motion_raw.py")
            sftp.put(str(ROOT / "vision/swust-motion-raw.service"), REMOTE + "/swust-motion-raw.service")
            sftp.put(str(ROOT / "firmware/app/robot_config.h"), REMOTE + "/motion_raw_source_config.h")
        command("/usr/bin/python3 -c 'import serial; print(serial.__version__)'")
        command("install -m 644 " + REMOTE + "/swust-motion-raw.service /etc/systemd/system/swust-motion-raw.service", True)
        command("systemctl daemon-reload", True)
        # 普通启动仅由Conflicts释放串口，不改其他服务的开机启用设置。
        if autostart:
            # 同时启用两个互斥服务会造成开机争抢。只有显式选择开机采集时
            # 才禁用冲突服务的开机项，并保存清单，便于后续恢复原入口。
            conflicts = {"swust-vision.service", "swust-stop-trace-test.service",
                         "swust-flow-raw-capture.service", "swust-station-motion-test.service",
                         "swust-dual-camera-calibration.service", "swust-calibration-web.service"}
            listing = command("systemctl list-unit-files --state=enabled --no-legend --no-pager")
            enabled = sorted({line.split()[0] for line in listing.splitlines() if line.split()} & conflicts)
            if enabled:
                import time
                history = REMOTE + "/motion_raw_previous_autostart_" + str(time.time_ns()) + ".json"
                with client.open_sftp() as sftp:
                    with sftp.file(history, "w") as history_file:
                        history_file.write(json.dumps(enabled))
                command("systemctl disable " + " ".join(enabled), True)
                print("开机串口改由原始记录服务占用；原开机服务清单已保存：" + history)
            command("systemctl enable swust-motion-raw.service", True)
        command("systemctl restart swust-motion-raw.service", True)
        print(command("systemctl is-active swust-motion-raw.service"), end="")
        print(command("journalctl -u swust-motion-raw.service -n 8 --no-pager", True), end="")
        print("记录目录：" + REMOTE + "/motion_raw；需当前源码编译烧录，USART1=1000000。")
        print("READY只表示串口已打开；HEALTH中的frames持续增加才表示收到有效原始记录。")
    finally:
        client.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.137.168")
    parser.add_argument("--autostart", action="store_true", help="同时设置原始日志服务开机启动")
    parser.add_argument("--credentials-stdin", action="store_true", help="从stdin读取含password的JSON；不写入文件")
    args = parser.parse_args()
    password = json.load(sys.stdin)["password"] if args.credentials_stdin else getpass.getpass("Jetson密码：")
    start(args.host, password, args.autostart)


if __name__ == "__main__":
    main()
