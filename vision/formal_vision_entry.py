from camera_bindings import CAMERA_SIZES
"""正式视觉启动入口：先验证发布包、原图模式、串口独占，再公布就绪。

准备失败直接退出，由部署器恢复上一服务。就绪文件仅证明软件/设备打开成功，
不代表主控已烧录相同模式，也不代表实车抓取完成验收。此入口不发送运动指令。
"""

import hashlib
import json
import os
from pathlib import Path


def verify_release(folder):
    folder = Path(folder)
    manifest = json.loads((folder / "release.json").read_text(encoding="utf8"))
    for name, expected in manifest["files"].items():
        if (
            Path(name).name != name
            or hashlib.sha256((folder / name).read_bytes()).hexdigest() != expected
        ):
            raise ValueError("发布文件摘要不符：" + name)
    from dynamic_pick_service import DynamicPickService
    from dynamic_inference import calibration_digest
    from held_station_profile import load_held_station

    config = json.loads(
        (folder / "dynamic_pick_calibration.json").read_text(encoding="utf8")
    )
    DynamicPickService(None, None, config).load()
    if calibration_digest(config) != manifest["dynamic_digest"]:
        raise ValueError("动态算法/颜色/几何摘要不一致")
    held = json.loads(
        (folder / "held_station_calibration.json").read_text(encoding="utf8")
    )
    load_held_station(held["pickup_yaw_deg"], folder / "held_station_calibration.json")
    return manifest


def check_devices(bindings, opener=None):
    import cv2
    from recognition import open_camera
    from qr_capture import configure_qr_exposure

    opener = opener or open_camera
    resolved = [os.path.realpath(path) for path in bindings.values()]
    if len(set(resolved)) != 3 or not all(
        os.path.exists(path) for path in bindings.values()
    ):
        raise ValueError("三路相机缺失或绑定重复")
    for role in ("qr", "gripper", "station"):
        size = CAMERA_SIZES[role]
        if role == "qr":
            configure_qr_exposure(bindings[role])
        capture = opener(
            bindings[role],
            cv2.CAP_V4L2,
            group=(
                None if role == "qr" else ("ring" if role == "station" else "material")
            ),
            size=size,
        )
        try:
            if not capture.isOpened():
                raise ValueError("相机无法打开：" + role)
            for _ in range(4):
                ok, image = capture.read()
                if not ok or image is None or image.shape[:2] != size[::-1]:
                    raise ValueError("相机原图模式不符：" + role)
        finally:
            capture.release()


def main():
    import serial
    from SWUST2026 import VisionService

    folder = Path(__file__).resolve().parent
    ready = folder / "ready.json"
    if ready.exists():
        ready.unlink()
    manifest = verify_release(folder)
    # 正式扫码沿用实测配置，避免继承旧测试环境。
    os.environ.update(
        SWUST_QR_NATIVE_MJPEG="1",
        SWUST_QR_EXPOSURE_US="2000",
        SWUST_QR_WORKER_URL=manifest["worker_url"],
        SWUST_QR_ONLY="0",
        SWUST_RECOGNITION_CAMERA=manifest["bindings"]["qr"],
    )
    check_devices(manifest["bindings"])
    port = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.1, exclusive=True)
    try:
        # 按发布包固定角色；不接受旧服务环境把材料、三圆相机指向同一接口。
        os.environ.update(
            SWUST_DYNAMIC_CONFIG=str(folder / "dynamic_pick_calibration.json"),
            SWUST_HELD_STATION_CONFIG=str(folder / "held_station_calibration.json"),
            SWUST_COLOR_CAMERA_MATERIAL=manifest["bindings"]["gripper"],
            SWUST_COLOR_CAMERA_RING=manifest["bindings"]["station"],
            SWUST_RECOGNITION_CAMERA=manifest["bindings"]["qr"],
        )
        os.environ["SWUST_WORKER_TOKEN"] = (
            (folder / "worker-token.txt").read_text().strip()
        )
        service = VisionService(port)
        ready.write_text(
            json.dumps(
                dict(
                    release=manifest["release"],
                    dynamic_digest=manifest["dynamic_digest"],
                    pid=os.getpid(),
                    baud=115200,
                    cameras=manifest["bindings"],
                )
            ),
            encoding="utf8",
        )
        service.run()
    finally:
        if ready.exists():
            ready.unlink()
        port.close()


if __name__ == "__main__":
    main()
