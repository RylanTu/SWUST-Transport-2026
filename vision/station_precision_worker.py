"""电脑视觉服务：提供三圆定位和静态夹爪修正计算，不直接控制车辆。"""

import argparse
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import cv2
import numpy as np
from station_precision import locate
from calibration_runtime import RuntimeCalibration
from dual_camera_model import grip_feature

VERSION = "calibrated-worker-v3"


def health_status(runtime, dynamic):
    """健康状态同时说明实际加载的功能，避免静态服务被当成动态服务就绪。"""
    from dynamic_inference import calibration_digest
    return dict(version=VERSION, calibration_sha256=runtime.digest if runtime else None,
                mode=('combined' if runtime and dynamic else 'dynamic' if dynamic else
                      'station-and-static-gripper' if runtime else 'unconfigured'), serial_owner=False,
                capabilities=(['station', 'static-gripper'] if runtime else []) +
                             (['dynamic-v2'] if dynamic else []),
                dynamic_calibration_sha256=calibration_digest(dynamic.settings) if dynamic else None)


def serve(host, port, token, calibration=None, dynamic_calibration=None):
    runtime = RuntimeCalibration(calibration, "station") if calibration else None
    dynamic = None
    if dynamic_calibration:
        from dynamic_pick_service import DynamicPickService
        dynamic = DynamicPickService(None, None, json.loads(Path(dynamic_calibration).read_text(encoding='utf-8')))
        dynamic.load()
    # 最多同时处理两张图，满载立即返回 503，避免请求排队后输出陈旧坐标。
    capacity = threading.BoundedSemaphore(2)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if (
                self.path != "/health"
                or self.headers.get("Authorization") != "Bearer " + token
            ):
                self.send_error(403)
                return
            data = json.dumps(health_status(runtime, dynamic)).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_POST(self):
            self.connection.settimeout(3)
            if (
                self.path not in ("/locate", "/gripper", "/dynamic")
                or self.headers.get("Authorization") != "Bearer " + token
            ):
                self.send_error(403)
                return
            if not capacity.acquire(blocking=False):
                self.send_error(503)
                return
            try:
                length = int(self.headers["Content-Length"])
                if not 0 < length <= 8 * 1024 * 1024:
                    raise ValueError("frame length")
                if self.path == '/dynamic':
                    from dynamic_pick_service import detect
                    from dynamic_inference import calibration_digest
                    if dynamic is None:
                        raise ValueError('DYNAMIC NEED CAL')
                    digest = calibration_digest(dynamic.settings)
                    if self.headers.get('X-Calibration') != digest:
                        raise ValueError('DYNAMIC CALIBRATION MISMATCH')
                    frame = cv2.imdecode(np.frombuffer(self.rfile.read(length), np.uint8), cv2.IMREAD_COLOR)
                    if frame is None:
                        raise ValueError('DYNAMIC IMAGE')
                    pose = np.asarray(json.loads(self.headers['X-Pose']), float)
                    if pose.shape != (3,) or not np.isfinite(pose).all():
                        raise ValueError('DYNAMIC POSE')
                    color = self.headers['X-Color']
                    material = dict(dynamic.settings['materials'][color], color=color)
                    previous = json.loads(self.headers.get('X-Previous', 'null'))
                    if previous is not None:
                        previous = np.asarray(previous, float)
                        if previous.shape != (2,) or not np.isfinite(previous).all():
                            raise ValueError('DYNAMIC PREVIOUS')
                    points = detect(frame, dynamic.geometry, pose, material, previous)
                    data = json.dumps(dict(points=[p.tolist() for p in points], calibration_sha256=digest)).encode()
                    self.send_response(200)
                    self.send_header('X-Request-ID', self.headers.get('X-Request-ID', ''))
                    self.send_header('Content-Length', str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    return
                x, y, w, h = json.loads(self.headers["X-ROI"])
                if not (
                    0 <= x < 1920
                    and 0 <= y < 1080
                    and 0 < w <= 1920 - x
                    and 0 < h <= 1080 - y
                ):
                    raise ValueError("ROI range")
                crop = cv2.imdecode(
                    np.frombuffer(self.rfile.read(length), np.uint8), cv2.IMREAD_COLOR
                )
                if crop is None or crop.shape[:2] != (h, w):
                    raise ValueError("frame dimensions")
                frame = np.zeros((1080, 1920, 3), np.uint8)
                frame[y : y + h, x : x + w] = crop
                if runtime:
                    if [x, y, w, h] != [0, 0, 1920, 1080]:
                        raise ValueError(
                            "Calibrated runtime requires full native frame"
                        )
                    if self.path == "/gripper":
                        grip = RuntimeCalibration(calibration, "gripper")
                        frame = grip.correct(frame)
                        observation = json.loads(self.headers["X-Observation"])
                        anchor = json.loads(self.headers["X-Anchor"])
                        if len(anchor) != 2 or not all(np.isfinite(v) for v in anchor):
                            raise ValueError("Target anchor required")
                        observation["feature"] = grip_feature(
                            frame, self.headers.get("X-Color", "1"), anchor
                        )
                        if (
                            observation["feature"]
                            and np.hypot(
                                observation["feature"]["u"] - anchor[0],
                                observation["feature"]["v"] - anchor[1],
                            )
                            > 80
                        ):
                            raise ValueError("Target moved outside association radius")
                        observation["space"] = "undistorted_native"
                        if observation["feature"] is None:
                            raise ValueError("No target")
                        result = dict(
                            correction=grip.correction(observation),
                            calibration_sha256=grip.digest,
                            motion_sent=False,
                        )
                    else:
                        frame = runtime.correct(frame)
                        result = locate(
                            frame, json.loads(self.headers.get("X-Previous", "null"))
                        )
                        if result:
                            result["coordinate_space"] = "undistorted_native"
                            result["reference"] = runtime.profile["reference"][
                                "feature"
                            ]
                            result["calibration_sha256"] = runtime.digest
                elif self.path == "/gripper":
                    raise ValueError("Calibration required")
                else:
                    result = locate(
                        frame, json.loads(self.headers.get("X-Previous", "null"))
                    )
                data = json.dumps(result).encode()
                self.send_response(200)
                self.send_header("X-Request-ID", self.headers.get("X-Request-ID", ""))
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            except (ValueError, KeyError, TypeError, cv2.error):
                self.send_error(400)
            except (TimeoutError, ConnectionError, OSError):
                pass
            finally:
                capacity.release()

    ThreadingHTTPServer((host, port), Handler).serve_forever()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="192.168.137.1")
    p.add_argument("--calibration", type=Path)
    p.add_argument("--port", type=int, default=18978)
    p.add_argument("--token-file", type=Path, required=True)
    p.add_argument("--dynamic-calibration", type=Path)
    a = p.parse_args()
    serve(a.host, a.port, a.token_file.read_text().strip(), a.calibration, a.dynamic_calibration)
