"""构建可审查的正式视觉发布包；默认只本地准备，不连接Jetson。"""

import argparse
import hashlib
import json
import shutil
import sys
import uuid
from pathlib import Path
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "vision"))
from dynamic_pick_service import DynamicPickService
from dynamic_inference import calibration_digest
from held_station_profile import load_held_station
from camera_bindings import GRIPPER_CAMERA, STATION_CAMERA, QR_CAMERA


def prepare(dynamic, held, token, worker_url, output):
    url = urlparse(worker_url)
    if (
        url.scheme != "http"
        or not url.hostname
        or url.username
        or url.password
        or url.path not in ("", "/")
        or url.query
        or url.fragment
    ):
        raise ValueError("电脑地址应为局域网HTTP服务根地址，不带凭据或路径")
    config = json.loads(Path(dynamic).read_text(encoding="utf8"))
    config["worker_url"] = worker_url.rstrip("/")
    DynamicPickService(None, None, config).load()
    held_config = json.loads(Path(held).read_text(encoding="utf8"))
    load_held_station(held_config["pickup_yaw_deg"], held)
    bindings = dict(gripper=GRIPPER_CAMERA, station=STATION_CAMERA, qr=QR_CAMERA)
    for data, role in ((config, "gripper"), (held_config, "station")):
        report = data.get("calibration_report", {})
        if report.get("binding", {}).get("device") != bindings[role]:
            raise ValueError("运行配置缺少相机绑定验收：" + role)
    secret = Path(token).read_text().strip()
    if len(secret) < 24 or any(c.isspace() for c in secret):
        raise ValueError("共享令牌必须至少24个非空白字符")
    release_id = uuid.uuid4().hex
    folder = Path(output) / release_id
    folder.mkdir(parents=True, exist_ok=False)
    for source in (ROOT / "vision").iterdir():
        if (
            source.suffix in (".py", ".json")
            and not source.name.startswith("test_")
            and ".example." not in source.name
        ):
            shutil.copy2(source, folder / source.name)
    (folder / "dynamic_pick_calibration.json").write_text(
        json.dumps(config, ensure_ascii=False, indent=2), encoding="utf8"
    )
    shutil.copyfile(held, folder / "held_station_calibration.json")
    (folder / "worker-token.txt").write_text(secret, encoding="utf8")
    shutil.copyfile(ROOT / "tools/formal_vision_install.sh", folder / "install.sh")
    files = {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in folder.iterdir()
        if p.is_file()
    }
    manifest = dict(
        version=1,
        release=release_id,
        files=files,
        bindings=bindings,
        baud=115200,
        dynamic_digest=calibration_digest(config),
        worker_url=worker_url.rstrip("/"),
    )
    (folder / "release.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf8"
    )
    return folder


def check_worker(health, manifest):
    if (
        health.get("version") != "calibrated-worker-v3"
        or "dynamic-v2" not in health.get("capabilities", [])
        or health.get("dynamic_calibration_sha256") != manifest["dynamic_digest"]
        or health.get("serial_owner") is not False
    ):
        raise ValueError("电脑识别端版本、参数摘要或串口所有权不匹配")


def deploy(folder, host, user, password, autostart=False, client_factory=None):
    """固定主机指纹；口令走stdin，不出现在命令行、日志及发布包内。"""
    import paramiko
    from deploy_dual_camera_calibration import Pinned
    import shlex

    folder = Path(folder)
    manifest = json.loads((folder / "release.json").read_text())
    release = manifest["release"]
    if len(release) != 32 or any(c not in "0123456789abcdef" for c in release):
        raise ValueError("发布编号无效")
    for name, checksum in manifest["files"].items():
        if (
            Path(name).name != name
            or hashlib.sha256((folder / name).read_bytes()).hexdigest() != checksum
        ):
            raise ValueError("上传前发布包校验失败")
    c = client_factory() if client_factory else paramiko.SSHClient()
    c.set_missing_host_key_policy(Pinned())
    remote = "/tmp/swust-formal-" + release
    try:
        c.connect(
            host,
            username=user,
            password=password,
            timeout=8,
            allow_agent=False,
            look_for_keys=False,
        )

        def command(text, admin=False):
            stdin, stdout, stderr = c.exec_command(
                ('sudo -S -p "" ' if admin else "") + text, timeout=90
            )
            if admin:
                stdin.write(password + "\n")
                stdin.flush()
            # 合并两个输出通道后统一排空，避免stderr填满而stdout一直等待EOF。
            stdout.channel.set_combine_stderr(True)
            out = stdout.read().decode("utf8", "replace")
            if stdout.channel.recv_exit_status():
                raise RuntimeError("Jetson安装失败：" + out[-3000:])
            return out

        command("mkdir -m 700 " + shlex.quote(remote))
        with c.open_sftp() as sftp:
            for p in folder.iterdir():
                if p.is_file():
                    sftp.put(str(p), remote + "/" + p.name)
                    sftp.chmod(remote + "/" + p.name, 0o600)
        return command(
            "bash "
            + shlex.quote(remote + "/install.sh")
            + " "
            + shlex.quote(remote)
            + " "
            + ("1" if autostart else "0"),
            True,
        )
    finally:
        c.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--dynamic", type=Path)
    p.add_argument("--held", type=Path)
    p.add_argument("--token", type=Path)
    p.add_argument("--worker-url", default="http://192.168.137.1:18978")
    p.add_argument(
        "--output", type=Path, default=ROOT / "output/formal-vision-releases"
    )
    p.add_argument("--deploy", type=Path)
    p.add_argument("--host", default="192.168.137.168")
    p.add_argument("--user", default="rylantu")
    p.add_argument("--autostart", action="store_true")
    a = p.parse_args()
    if a.deploy:
        print(
            deploy(
                a.deploy,
                a.host,
                a.user,
                sys.stdin.readline().rstrip("\r\n"),
                a.autostart,
            )
        )
    else:
        if not all((a.dynamic, a.held, a.token)):
            p.error("本地准备需要 --dynamic --held --token")
        print(prepare(a.dynamic, a.held, a.token, a.worker_url, a.output))
