from camera_bindings import STATION_CAMERA, CAMERA_FPS
"""Jetson 三圆定位桥：采集新帧，选择电脑或本机识别，再回复主控。

收到 J 请求才定位；Z 回复包含三个带符号的五字符字段。
U/V 相对标准停车姿态的偏差单位为 0.1 像素，倾角偏差为 0.01 度。
这里只提供观测值，不主动发车或抓取；倾角字段不代表授权视觉控制车头。
"""

import argparse
import json
import math
import os
import uuid
from urllib.error import HTTPError, URLError
import threading
import time
from pathlib import Path
from urllib.request import Request, urlopen
import cv2
import numpy as np

# 时间均为单调时钟的秒数，不能与日志的墙上时间混用。
POSITION_TIMEOUT_S = 6
REMOTE_TIMEOUT_S = 1.0
REMOTE_RETRY_COOLDOWN_S = 5
MAX_RESULT_AGE_S = 1.0
STABILITY_WINDOW_S = 2.0
STABILITY_DISTANCE_PX = 1.0
STABLE_FRAME_COUNT = 3
TRANSIENT_HTTP_CODES = (408, 429, 502, 503, 504)


def encode_delta(result, reference):
    d = [
        result["u"] - reference["u"],
        result["v"] - reference["v"],
        result["line_angle_deg"] - reference["line_angle_deg"],
    ]
    d[2] = (d[2] + 180) % 360 - 180
    values = [round(d[0] * 10), round(d[1] * 10), round(d[2] * 100)]
    if not all(math.isfinite(v) and abs(v) <= 9999 for v in values):
        raise ValueError("feature range")
    return "".join("%+05d" % v for v in values)


class LatestCamera:
    """常驻取流线程只保留最新帧，避免定位请求读到队列中的历史画面。"""
    def __init__(self, device, size=(1920, 1080)):
        self.size = tuple(size)
        if os.name == 'posix':
            # 定位/标定保留原尺寸；只更换解码器，不缩图或重新JPEG编码。
            fps = CAMERA_FPS['station' if device == STATION_CAMERA else 'gripper']
            pipeline = (
                'v4l2src device=%s ! image/jpeg,width=%d,height=%d,framerate=%d/1 ! '
                'jpegparse ! nvv4l2decoder mjpeg=1 ! nvvidconv ! video/x-raw,format=BGRx ! '
                'videoconvert ! video/x-raw,format=BGR ! appsink max-buffers=1 drop=true sync=false'
            ) % (json.dumps(str(device)), size[0], size[1], fps)
            self.capture = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        else:
            self.capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
            self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
            self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
            self.capture.set(cv2.CAP_PROP_FPS, CAMERA_FPS["station" if device == STATION_CAMERA else "gripper"])
        # 使用UVC原生枚举，避免OpenCV版本把0.75截断成手动曝光。
        from qr_capture import configure_qr_exposure
        try:
            configure_qr_exposure(device)
        except Exception:
            self.capture.release()
            raise
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.condition = threading.Condition()
        self.frame = None
        self.seq = 0
        self.stamp = 0
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        while not self.stop.is_set():
            ok, frame = self.capture.read()
            if ok and frame is not None and frame.shape[:2] == self.size[::-1]:
                with self.condition:
                    self.frame = frame
                    self.seq += 1
                    self.stamp = time.monotonic()
                    self.condition.notify_all()
            else:
                time.sleep(0.02)

    def fresh(self, minimum, timeout=3, stamped=False):
        with self.condition:
            if not self.condition.wait_for(
                lambda: self.seq > minimum, timeout=max(0.001, timeout)
            ):
                raise ValueError("CAMERA STALE")
            if time.monotonic() - self.stamp > 0.25:
                raise ValueError("CAMERA STALE")
            return (
                (self.frame, self.seq, self.stamp)
                if stamped
                else (self.frame, self.seq)
            )

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
        if not self.thread.is_alive():
            self.capture.release()
        else:
            raise RuntimeError('CAMERA READ BLOCKED；不能启动第二个读帧线程')


class StationMotionBridge:
    def __init__(self, config):
        self.config = config
        if config.get("local_fallback_enabled"):
            self._local_calibration()
        self.camera = LatestCamera(config["camera"])
        self.previous = None
        self.last = None
        self.camera.fresh(24)  # 等待相机预热，之后每次请求不再重新打开设备。

    def infer(self, frame, timeout=3):
        roi = [0, 0, 1920, 1080]
        if self.last and not self.config.get("calibration_sha256"):
            rings = self.last["circles"]
            x = max(0, int(min(u - 1.9 * r - 24 for u, v, r in rings)))
            y = max(0, int(min(v - 1.9 * r - 24 for u, v, r in rings)))
            right = min(1920, int(max(u + 1.9 * r + 25 for u, v, r in rings)))
            bottom = min(1080, int(max(v + 1.9 * r + 25 for u, v, r in rings)))
            roi = [x, y, right - x, bottom - y]
        x, y, w, h = roi
        gray = cv2.cvtColor(frame[y : y + h, x : x + w], cv2.COLOR_BGR2GRAY)
        ok, encoded = cv2.imencode(".png", gray, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            raise ValueError("ENCODE ERROR")
        request_id = uuid.uuid4().hex
        request = Request(
            self.config["worker_url"].rstrip("/") + "/locate",
            data=encoded.tobytes(),
            headers={
                "X-Request-ID": request_id,
                "Authorization": "Bearer " + self.config["token"],
                "X-ROI": json.dumps(roi),
                "X-Previous": json.dumps(self.previous),
                "Content-Type": "image/png",
            },
        )
        with urlopen(request, timeout=max(0.001, timeout)) as response:
            if response.headers.get("X-Request-ID") != request_id:
                raise ValueError("WORKER REQUEST MISMATCH")
            payload = response.read(65537)
            if len(payload) > 65536:
                raise ValueError("WORKER RESPONSE TOO LARGE")
            r = json.loads(payload)
        if r is not None:
            if not isinstance(r, dict):
                raise ValueError("WORKER RESPONSE INVALID")
            for feature in (r, r.get("reference", {})):
                if not all(
                    isinstance(feature.get(k), (int, float))
                    and math.isfinite(feature[k])
                    for k in ("u", "v", "line_angle_deg")
                ):
                    raise ValueError("WORKER FEATURE INVALID")
            if not (0 <= r["u"] < 1920 and 0 <= r["v"] < 1080):
                raise ValueError("WORKER FEATURE RANGE")
        if (
            self.config.get("calibration_sha256")
            and r
            and r.get("calibration_sha256") != self.config["calibration_sha256"]
        ):
            raise ValueError("CALIBRATION VERSION MISMATCH")
        self.last = r
        self.previous = r["search_circles"] if r else None
        return r

    def _local_calibration(self):
        from calibration_runtime import RuntimeCalibration

        path = Path(self.config["calibration_file"])
        if not path.is_absolute():
            path = Path(__file__).resolve().parent / path
        # 每帧重新验收文件，防止运行期间替换标定后混用两套参考坐标。
        runtime = RuntimeCalibration(path, "station")
        if (
            not self.config.get("calibration_sha256")
            or runtime.digest != self.config["calibration_sha256"]
        ):
            raise ValueError("LOCAL CALIBRATION VERSION MISMATCH")
        return runtime

    def infer_local(self, frame):
        from station_precision import locate

        runtime = self._local_calibration()
        # 与电脑端的无损灰度传输、BGR 解码保持一致，避免切换后输入不同。
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corrected = runtime.correct(cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR))
        result = locate(corrected, self.previous)
        if result:
            result.update(
                coordinate_space="undistorted_native",
                reference=runtime.profile["reference"]["feature"],
                calibration_sha256=runtime.digest,
            )
        self.last = result
        self.previous = result["search_circles"] if result else None
        return result

    def position(self):
        """一次请求只返回同一后端的稳定新观测，失效时清空搜索种子。

        电脑失联允许本次请求切到本机；恢复电脑仅在下一次请求开始时尝试。
        同步识别不能中途取消，所以返回后仍需检查帧龄和总期限。
        """
        minimum = self.camera.seq + 1
        rows = []
        deadline = time.monotonic() + POSITION_TIMEOUT_S
        self.last = None
        self.previous = None
        local = bool(
            self.config.get("local_fallback_enabled")
        ) and time.monotonic() < getattr(self, "remote_retry_at", 0)
        while time.monotonic() < deadline:
            frame, minimum, stamp = self.camera.fresh(
                minimum, timeout=min(3, deadline - time.monotonic()), stamped=True
            )
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            failed = False
            try:
                result = (
                    self.infer_local(frame)
                    if local
                    else self.infer(frame, timeout=min(REMOTE_TIMEOUT_S, remaining))
                )
            except HTTPError as exc:
                # 认证、协议与标定错误必须暴露，不能用本机回退掩盖配置问题。
                if exc.code not in TRANSIENT_HTTP_CODES:
                    raise
                result = None
                failed = True
            except (URLError, TimeoutError, ConnectionError, OSError):
                if local:
                    raise
                result = None
                failed = True
            if failed and self.config.get("local_fallback_enabled"):
                local = True
                self.remote_retry_at = time.monotonic() + REMOTE_RETRY_COOLDOWN_S
                self.last = None
                self.previous = None
                rows = []
                print("Station backend: Jetson local (PC unavailable)", flush=True)
                # 等待电脑超时的那一帧已可能过期，下一轮必须重新取帧。
                continue
            now = time.monotonic()
            if now >= deadline:
                break
            if result is None or now - stamp > MAX_RESULT_AGE_S:
                self.last = None
                self.previous = None
                rows = []
                time.sleep(min(0.05, max(0, deadline - now)))
                continue
            row = [result["u"], result["v"], result["line_angle_deg"]]
            if rows and (
                now - rows[0][0] > STABILITY_WINDOW_S
                or np.linalg.norm(np.array(row[:2]) - np.array(rows[-1][1][:2]))
                > STABILITY_DISTANCE_PX
            ):
                rows = []
            rows.append((stamp, row))
            if len(rows) >= STABLE_FRAME_COUNT:
                med = np.median([r[1] for r in rows[-STABLE_FRAME_COUNT:]], axis=0)
                backend = "jetson" if local else "pc"
                if getattr(self, "backend", None) != backend:
                    print("Station backend:", backend, flush=True)
                self.backend = backend
                return dict(
                    u=float(med[0]),
                    v=float(med[1]),
                    line_angle_deg=float(med[2]),
                    reference=result.get("reference"),
                    backend=backend,
                )
        self.last = None
        self.previous = None
        raise ValueError("THREE RING TIMEOUT")


def run(config):
    import serial
    from vision_protocol import VisionSerial, MSG_ERROR, MSG_STATUS

    bridge = StationMotionBridge(config)
    port = None
    try:
        port = serial.Serial(config.get("serial", "/dev/ttyUSB0"), 9600, timeout=0.1)
        wire = VisionSerial(port)
        while True:
            command = wire.receive()
            if command == "J":
                try:
                    result = bridge.position()
                    reference = result.get("reference")
                    if not reference:
                        raise ValueError("CALIBRATED REFERENCE REQUIRED")
                    wire.send(encode_delta(result, reference), ord("Z"))
                except Exception as exc:
                    print("Station test:", type(exc).__name__, str(exc), flush=True)
                    bridge.last = None
                    bridge.previous = None
                    wire.send("STATION FAILED", MSG_ERROR)
            elif command == "h":
                wire.send("ready", MSG_STATUS)
            elif command == "end":
                break
            elif not command:
                time.sleep(0.005)
    finally:
        if port is not None:
            port.close()
        bridge.camera.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--config", type=Path, required=True)
    a = p.parse_args()
    run(json.loads(a.config.read_text()))
