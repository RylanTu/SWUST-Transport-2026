"""电脑视觉服务：提供三圆定位和静态夹爪修正计算，不直接控制车辆。"""

import argparse
import json
import threading
import socket
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from release_identity import source_digest
# 固定为本进程启动版本；健康检查不能重新读取磁盘冒充已加载版本。
LOADED_SOURCE_SHA256 = source_digest()
import cv2
import numpy as np
from station_precision import locate
from calibration_runtime import RuntimeCalibration
from dual_camera_model import grip_feature

VERSION = "calibrated-worker-v3"


def health_status(runtime, dynamic):
    """健康状态同时说明实际加载的功能，避免静态服务被当成动态服务就绪。"""
    from dynamic_inference import calibration_digest
    return dict(version=VERSION, source_sha256=LOADED_SOURCE_SHA256, calibration_sha256=runtime.digest if runtime else None,
                mode=('combined' if runtime and dynamic else 'dynamic' if dynamic else
                      'station-and-static-gripper' if runtime else 'unconfigured'), serial_owner=False,
                capabilities=(['station', 'static-gripper'] if runtime else []) +
                             (['dynamic-v2'] if dynamic else []) + ['qr-v1', 'qr-native-v1'],
                dynamic_calibration_sha256=calibration_digest(dynamic.settings) if dynamic else None)


def serve(host, port, token, calibration=None, dynamic_calibration=None, run=True, raw_pick_trial=False):
    runtime = RuntimeCalibration(calibration, "station") if calibration else None
    dynamic = None
    if dynamic_calibration:
        from dynamic_pick_service import DynamicPickService
        dynamic = DynamicPickService(None, None,
            json.loads(Path(dynamic_calibration).read_text(encoding='utf-8')),
            calibration_trial=raw_pick_trial)
        dynamic.load()
    # 最多同时处理两张图，满载立即返回 503，避免请求排队后输出陈旧坐标。
    capacity = threading.BoundedSemaphore(2)
    preview_lock = threading.Lock()
    # 试抓电脑端保留输入压缩原图；按进程批次分目录，不滚动覆盖早先颜色。
    archive = None
    if raw_pick_trial:
        from pc_pick_archive import PcPickArchive
        archive = PcPickArchive(Path(__file__).resolve().parents[1] / 'output/raw-pick-worker/captures')
    # 启动时加载ZBar，避免任务板经过时首帧承担动态库初始化。
    from recognition import read_moving_task_qr
    read_moving_task_qr(np.zeros((32, 32), dtype=np.uint8))

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def setup(self):
            super().setup()
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        def log_message(self, *args):
            pass

        def do_GET(self):
            if (
                self.path != "/health"
                or self.headers.get("Authorization") != "Bearer " + token
            ):
                self.send_error(403)
                return
            state = health_status(runtime, dynamic)
            state['archive_warning'] = archive.space.reason if archive else None
            data = json.dumps(state).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_POST(self):
            self.connection.settimeout(3)
            if (
                self.path not in ("/locate", "/gripper", "/dynamic", "/qr")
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
                if self.path == '/qr':
                    # 扫码复用同一电脑服务和认证；不需要机械臂/三圆标定。
                    from recognition import read_moving_task_qr
                    if length > 1000000:
                        raise ValueError('QR frame length')
                    started = time.perf_counter()
                    encoded = self.rfile.read(length)
                    received = time.perf_counter()
                    frame = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_GRAYSCALE)
                    decoded = time.perf_counter()
                    if frame is None or frame.shape[0] > 960 or frame.shape[1] > 1280:
                        raise ValueError('QR frame dimensions')
                    found = read_moving_task_qr(frame)
                    recognized = time.perf_counter()
                    data = json.dumps({'value': None if found is None else found['value']}).encode()
                    self.send_response(200)
                    self.send_header('Content-Length', str(len(data)))
                    # 同一电脑时钟上的分段耗时；不与Jetson时间戳直接相减。
                    self.send_header('Server-Timing', 'upload;dur=%.3f,jpeg;dur=%.3f,qr;dur=%.3f' % (
                        (received-started)*1000, (decoded-received)*1000,
                        (recognized-decoded)*1000))
                    self.end_headers()
                    self.wfile.write(data)
                    # 展示使用原有JPEG，不重新编码；限频留图不影响每帧识别。
                    # 图片和结果单文件原子替换，UI不会读到半帧或错配结果。
                    # 按接收顺序更新展示，防止慢请求完成后覆盖较新的帧。
                    with preview_lock:
                        now = time.time()
                        if received > getattr(self.server, '_preview_received', 0):
                            if now - getattr(self.server, '_preview_time', 0) >= 0.5 or found is not None:
                                self.server._preview_time = now
                                self.server._preview_received = received
                                try:
                                    import base64, tempfile
                                    folder = Path(__file__).resolve().parents[1] / 'output/qr-preview'
                                    folder.mkdir(parents=True, exist_ok=True)
                                    payload = dict(time=now, value=None if found is None else found['value'], jpeg=base64.b64encode(encoded).decode('ascii'))
                                    # 成功图单独保留，不被仍在途的无结果帧覆盖。
                                    for name in (('latest.json','success.json') if found is not None else ('latest.json',)):
                                        with tempfile.NamedTemporaryFile(mode='w', encoding='utf8', dir=folder, delete=False) as preview:
                                            json.dump(payload, preview)
                                            temp = Path(preview.name)
                                        temp.replace(folder/name)
                                except OSError:
                                    pass  # 显示失败不改变已返回的扫码结果。
                    return
                if self.path == '/dynamic':
                    from dynamic_pick_service import detect, detect_all
                    from dynamic_inference import calibration_digest
                    if dynamic is None:
                        raise ValueError('DYNAMIC NEED CAL')
                    digest = calibration_digest(dynamic.settings)
                    if self.headers.get('X-Calibration') != digest:
                        raise ValueError('DYNAMIC CALIBRATION MISMATCH')
                    started = time.perf_counter()
                    encoded = self.rfile.read(length)
                    frame = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_COLOR)
                    if frame is None:
                        raise ValueError('DYNAMIC IMAGE')
                    pose = np.asarray(json.loads(self.headers['X-Pose']), float)
                    if pose.shape != (3,) or not np.isfinite(pose).all():
                        raise ValueError('DYNAMIC POSE')
                    color = self.headers['X-Color']
                    material = None if color=='*' else dict(dynamic.settings['materials'][color], color=color)
                    previous = json.loads(self.headers.get('X-Previous', 'null'))
                    if previous is not None:
                        previous = np.asarray(previous, float)
                        if previous.shape != (2,) or not np.isfinite(previous).all():
                            raise ValueError('DYNAMIC PREVIOUS')
                    window_header = self.headers.get('X-Stop-Window')
                    stop_window = None
                    if window_header is not None:
                        values = np.asarray(json.loads(window_header), float)
                        if (material is None or dynamic.geometry.c.get('plane_rectified') or
                            values.shape != (3,) or not np.isfinite(values).all() or values[2] <= 0):
                            raise ValueError('DYNAMIC STOP WINDOW')
                        stop_window = values[:2], values[2]
                    if color=='*':
                        groups=detect_all(frame,dynamic.geometry,pose,dynamic.settings['materials'])
                        payload=dict(colors={c:[p.tolist() for p in rows] for c,rows in groups.items()})
                    else:
                        points=detect(frame,dynamic.geometry,pose,material,previous,stop_window=stop_window)
                        payload=dict(points=[p.tolist() for p in points])
                    payload['calibration_sha256']=digest
                    if archive is not None:
                        archive.submit(encoded, dict(color=color, pose=pose.tolist(),
                            previous=None if previous is None else previous.tolist(),
                            stop_window=None if stop_window is None else list(values),
                            request_id=self.headers.get('X-Request-ID', ''),
                            compute_source='pc', elapsed_ms=(time.perf_counter()-started)*1000,
                            result=payload))
                    data=json.dumps(payload).encode()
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

    server = ThreadingHTTPServer((host, port), Handler)
    if run:
        server.serve_forever()
    return server


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="192.168.137.1")
    p.add_argument("--calibration", type=Path)
    p.add_argument("--port", type=int, default=18978)
    p.add_argument("--token-file", type=Path, required=True)
    p.add_argument("--dynamic-calibration", type=Path)
    p.add_argument("--raw-pick-trial", action="store_true", help="允许明确标记的实车试抓配置，不改变正式验收")
    a = p.parse_args()
    serve(a.host, a.port, a.token_file.read_text().strip(), a.calibration, a.dynamic_calibration,
          raw_pick_trial=a.raw_pick_trial)
