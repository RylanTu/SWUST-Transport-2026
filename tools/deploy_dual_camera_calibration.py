"""Install/start calibration endpoint; password comes from stdin, never argv."""

import argparse
import base64
import hashlib
import json
import secrets
from pathlib import Path
import paramiko

ROOT = Path(__file__).resolve().parents[1]
FINGERPRINT = "SHA256:QrX9hNUHK8lTiC0vyb7gGHmqdmTgekFb8tUFDETYEgA"


def calibration_agent_files():
    # 同目录算法模块含动态检测的延迟导入；整套Python模块部署避免漏传依赖。
    files = sorted(p.name for p in (ROOT / "vision").glob("*.py") if not p.name.startswith("test_"))
    if (ROOT / 'vision/color_calibration.json').exists():
        files.append('color_calibration.json')
    return files


class Pinned(paramiko.MissingHostKeyPolicy):
    def missing_host_key(self, client, host, key):
        fp = "SHA256:" + base64.b64encode(
            hashlib.sha256(key.asbytes()).digest()
        ).decode().rstrip("=")
        if fp != FINGERPRINT:
            raise RuntimeError("Jetson host key mismatch")


def deploy(host, user, password, restore=False, autostart=False):
    release = ROOT / "output/vision-release-local"
    if restore:
        manifest = json.loads((release / "manifest.json").read_text())
        for name, digest in manifest.items():
            if (
                Path(name).name != name
                or hashlib.sha256((release / name).read_bytes()).hexdigest() != digest
            ):
                raise ValueError("Release checksum mismatch")
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(Pinned())
    c.connect(
        host,
        username=user,
        password=password,
        timeout=8,
        allow_agent=False,
        look_for_keys=False,
    )

    def command(cmd, admin=False):
        i, o, e = c.exec_command(('sudo -S -p "" ' if admin else "") + cmd, timeout=25)
        if admin:
            i.write(password + "\n")
            i.flush()
        status = o.channel.recv_exit_status()
        output = o.read().decode("utf8", "replace")
        error = e.read().decode("utf8", "replace")
        if status:
            raise RuntimeError(cmd + ": " + error)
        return output

    try:
        if restore:
            command("systemctl stop swust-dual-camera-calibration", True)
            command("systemctl stop swust-station-motion-test", True)
            folder = "/home/rylantu/vision/station-motion-test"
            command("mkdir -p " + folder)
            s = c.open_sftp()
            for name in manifest:
                s.put(str(release / name), folder + "/" + name)
            s.chmod(folder + "/config.json", 0o600)
            s.close()
            command(
                "install -m 644 "
                + folder
                + "/swust-station-motion-test.service /etc/systemd/system/swust-station-motion-test.service",
                True,
            )
            command("systemctl daemon-reload", True)
            command("systemctl start swust-station-motion-test", True)
            command("systemctl is-active --quiet swust-station-motion-test", True)
            if autostart:
                command("systemctl disable swust-dual-camera-calibration", True)
                command("systemctl enable swust-station-motion-test", True)
            print("Motion-only vision service restored.")
            return
        folder = "/home/rylantu/vision/dual-camera-calibration"
        command("mkdir -p " + folder)
        token = ROOT / "tmp/dual-camera-calibration-token.txt"
        if not token.exists():
            token.parent.mkdir(parents=True, exist_ok=True)
            token.write_text(secrets.token_urlsafe(32))
        s = c.open_sftp()
        for name in calibration_agent_files():
            s.put(str(ROOT / "vision" / name), folder + "/" + name)
        s.put(str(token), folder + "/token.txt")
        s.chmod(folder + "/token.txt", 0o600)
        s.put(
            str(ROOT / "vision/swust-dual-camera-calibration.service"),
            "/tmp/swust-dual-camera-calibration.service",
        )
        s.close()
        command(
            "install -m 644 /tmp/swust-dual-camera-calibration.service /etc/systemd/system/swust-dual-camera-calibration.service",
            True,
        )
        command("systemctl daemon-reload", True)
        command("systemctl restart swust-dual-camera-calibration", True)
        command("systemctl is-active --quiet swust-dual-camera-calibration", True)
        if autostart:
            command("systemctl enable swust-dual-camera-calibration", True)
        print(
            "Calibration endpoint started. Camera/serial open only when requested. No actuator command sent."
        )
    finally:
        c.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="192.168.137.168")
    p.add_argument("--user", default="rylantu")
    p.add_argument("--restore", action="store_true")
    p.add_argument("--autostart", action="store_true")
    a = p.parse_args()
    import sys

    config = json.load(sys.stdin)
    try:
        deploy(a.host, a.user, config["password"], a.restore, a.autostart)
    except paramiko.AuthenticationException:
        print("SSH认证失败：请核对用户名、密码大小写及输入法。", file=sys.stderr)
        sys.exit(3)

    except (TimeoutError, paramiko.ssh_exception.NoValidConnectionsError):
        print("Jetson连接超时或SSH未就绪；可先打开本地标定页面，联网后重启入口。", file=sys.stderr)
        sys.exit(4)
