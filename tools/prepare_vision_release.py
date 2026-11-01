"""本地组装视觉发布目录，先验收标定再生成文件摘要，不连接 Jetson。"""

import argparse
import hashlib
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "vision"))
from calibration_runtime import RuntimeCalibration
from camera_bindings import STATION_CAMERA


def prepare(calibration):
    runtime = RuntimeCalibration(calibration, "station")
    folder = ROOT / "output/vision-release-local"
    folder.mkdir(parents=True, exist_ok=True)
    for name in (
        "station_motion_bridge.py",
        "station_precision.py",
        "station_ring.py",
        "calibration_runtime.py",
        "vision_protocol.py",
        "camera_bindings.py",
        "cameras-fixed.env",
        "swust-station-motion-test.service",
    ):
        shutil.copy2(ROOT / "vision" / name, folder / name)
    shutil.copy2(calibration, folder / "dual_camera_parameters.json")
    token = (ROOT / "tmp/station-motion-token.txt").read_text().strip()
    config = dict(
        camera=STATION_CAMERA,
        worker_url="http://192.168.137.1:18978",
        token=token,
        serial="/dev/ttyUSB0",
        calibration_sha256=runtime.digest,
        local_fallback_enabled=True,
        calibration_file="dual_camera_parameters.json",
    )
    (folder / "config.json").write_text(json.dumps(config, indent=2), encoding="utf8")
    names = (
        "station_motion_bridge.py",
        "station_precision.py",
        "station_ring.py",
        "calibration_runtime.py",
        "vision_protocol.py",
        "camera_bindings.py",
        "cameras-fixed.env",
        "swust-station-motion-test.service",
        "config.json",
        "dual_camera_parameters.json",
    )
    manifest = {n: hashlib.sha256((folder / n).read_bytes()).hexdigest() for n in names}
    (folder / "manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf8"
    )
    return folder


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--calibration", type=Path, required=True)
    print(prepare(p.parse_args().calibration))
