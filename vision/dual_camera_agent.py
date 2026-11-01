"""Jetson 标定端点：按请求选择相机，并通过 G 协议执行标定指令。

相机和串口按需打开；运动前确认 DUAL CAM V1 固件并独占串口事务。
动作超时不能自动重发，因为“没有应答”不等于“电机没有执行”。
"""

import argparse
import json
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from pathlib import Path
from urllib.parse import urlparse, parse_qs
import cv2
from station_motion_bridge import LatestCamera

DEVICES = dict(
    station="/dev/v4l/by-path/platform-70090000.xusb-usb-0:2.1:1.0-video-index0",
    gripper="/dev/v4l/by-path/platform-70090000.xusb-usb-0:2.4:1.0-video-index0",
)


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    # 兼容 Jetson 的 Python 3.6，该版本尚未提供标准 ThreadingHTTPServer。
    daemon_threads = True
    allow_reuse_address = True


class Agent:
    def __init__(self, port="/dev/ttyUSB0"):
        self.camera = None
        self.role = None
        self.camera_lock = threading.RLock()
        self.serial_lock = threading.Lock()
        self.port_path = port
        self.port = None
        self.seq = 0
        self.uncertain = False

    def frame(self, role, preview=False):
        if role not in DEVICES:
            raise ValueError("camera")
        with self.camera_lock:
            if self.role != role:
                if self.camera:
                    self.camera.close()
                self.camera = LatestCamera(DEVICES[role])
                self.role = role
                with self.camera.condition:
                    if not self.camera.condition.wait_for(
                        lambda: self.camera.seq >= 12, timeout=8
                    ):
                        raise ValueError("CAMERA WARMUP")
            frame, seq = self.camera.fresh(self.camera.seq)
            if preview:
                frame = cv2.resize(frame, (960, 540), interpolation=cv2.INTER_AREA)
            ok, data = cv2.imencode(
                ".jpg" if preview else ".png",
                frame,
                (
                    [cv2.IMWRITE_JPEG_QUALITY, 80]
                    if preview
                    else [cv2.IMWRITE_PNG_COMPRESSION, 1]
                ),
            )
            if not ok:
                raise ValueError("encode")
            node = os.path.basename(os.path.realpath(DEVICES[role]))
            name = Path("/sys/class/video4linux/" + node + "/name")
            return data.tobytes(), dict(
                sequence=seq,
                role=role,
                size=[1920, 1080],
                device=DEVICES[role],
                card=name.read_text().strip() if name.exists() else node,
            )

    def exchange(self, operation, value, timeout=25):
        """发送一个带序号的事务，只接受同序号应答；调用方须持有串口锁。"""
        if self.port is None:
            import serial

            self.port = serial.Serial(self.port_path, 9600, timeout=0.1, exclusive=True)
        self.seq = (self.seq + 1) % 100
        prefix = "%02d" % self.seq
        payload = ("%s%s%+04d" % (prefix, operation, value)).encode().ljust(15, b"\0")
        checksum = ord("G")
        for b in payload:
            checksum ^= b
        self.port.reset_input_buffer()
        self.port.write(bytes([255, ord("G")]) + payload + bytes([checksum, 254]))
        self.port.flush()
        buf = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            buf.extend(self.port.read(64))
            while buf:
                if buf[0] != 255:
                    del buf[0]
                    continue
                if len(buf) < 19:
                    break
                f = bytes(buf[:19])
                check = 0
                for b in f[1:17]:
                    check ^= b
                if f[-1] != 254 or f[-2] != check:
                    del buf[0]
                    continue
                del buf[:19]
                result = f[2:17].split(b"\0", 1)[0].decode("ascii", "replace")
                if f[1] == ord("G") and result.startswith(prefix):
                    return result[2:]
        if operation not in ("Q", "V", "I", "H"):
            self.uncertain = True
        raise ValueError("标定固件未应答；动作状态未知，未自动重试。请检查固件/串口。")

    def pose(self):
        version = self.exchange("Q", 0, 4)
        if version != "DUAL CAM V1":
            raise ValueError("请烧录DualCameraCalibration.hex；当前固件：" + version)
        raw = self.exchange("V", 0)
        precise = self.exchange("V", 2)
        yaw = self.exchange("I", 0)
        result = dict(
            version=version,
            ready=raw != "NOT READY",
            uncertain=self.uncertain,
            raw=raw,
            imu=yaw,
        )
        if re.fullmatch(r"Y[+-]\d{4}", yaw):
            result["imu_yaw_deg"] = int(yaw[1:]) / 10
        m = re.fullmatch(r"P([+-]\d{3})L(\d{3})Y(\d{3})", raw)
        n = re.fullmatch(r"T([+-]\d{4})A(\d{4})", precise)
        if m and n:
            result.update(
                push_mm=int(n[1]) / 10,
                lift_mm=int(m[2]),
                yaw_deg=int(n[2]) / 10,
                pose_source="推杆/升降为主控累计量；旋转为PWM输出，非外部实测",
            )
        return result

    def motion(self, action, value=0, confirmed=False):
        """唯一的标定运动入口：校验固件、确认状态、单位及范围后发送一次。"""
        if not self.serial_lock.acquire(False):
            raise ValueError("已有指令执行中")
        try:
            pose = self.pose()
            if action == "query":
                return pose
            if action == "recover":
                if not confirmed:
                    raise ValueError("先人工确认机构停稳、位置与读回一致")
                self.uncertain = False
                pose["uncertain"] = False
                return pose
            if self.uncertain:
                raise ValueError(
                    "上次动作未确认，请人工核对并重启标定会话，禁止继续叠加移动"
                )
            if not confirmed:
                raise ValueError("请确认现场空间及机械基准后再发送动作")
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError("动作数值无效")
            if action in ("forward", "lateral"):
                if value != int(value) or not 0 < abs(value) <= 20:
                    raise ValueError("底盘每次±1～20 mm")
                op, number = ("X" if action == "forward" else "Y"), int(value)
            elif action == "chassis_yaw":
                number = round(value * 10)
                if abs(number - value * 10) > 1e-6 or not 0 < abs(number) <= 50:
                    raise ValueError("底盘角度每次±0.1～5°")
                op = "W"
            elif action in ("push", "arm_yaw"):
                number = round(value * 10)
                if not pose.get("ready"):
                    raise ValueError("先建立准备位")
                if abs(number - value * 10) > 1e-6 or not 0 < abs(number) <= 50:
                    raise ValueError("每次±0.1～5 mm/°")
                op = "f" if action == "push" else "r"
            elif action == "lift":
                if not pose.get("ready"):
                    raise ValueError("先建立准备位")
                if (
                    value != int(value)
                    or not 0 <= value <= 135
                    or abs(value - pose["lift_mm"]) > 10
                ):
                    raise ValueError("升降绝对值0～135 mm，每次变化不超过10 mm")
                op, number = "D", int(value)
            elif action in ("prepare", "open", "close"):
                if action == "close" and not pose.get("ready"):
                    raise ValueError("先建立准备位")
                op, number = dict(prepare="P", open="O", close="C")[action], 0
            else:
                raise ValueError("不支持的标定动作")
            status = self.exchange(op, number)
            if status != "DONE":
                if status not in ("RANGE", "NOT READY", "ARM NOT SAFE"):
                    self.uncertain = True
                raise ValueError("主控未执行成功：" + status)
            return self.pose()
        finally:
            self.serial_lock.release()

    def close(self):
        if self.camera:
            self.camera.close()
        if self.port:
            self.port.close()


def serve(host, port, token, agent):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, code, data, kind="application/json", headers=None):
            if not isinstance(data, bytes):
                data = json.dumps(data, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            for k, v in (headers or {}).items():
                self.send_header(k, str(v))
            self.end_headers()
            self.wfile.write(data)

        def authorized(self):
            return self.headers.get("Authorization") == "Bearer " + token

        def do_GET(self):
            if not self.authorized():
                self.send(403, {})
                return
            try:
                path = urlparse(self.path)
                if path.path == "/health":
                    self.send(200, dict(version="dual-agent-v1", devices=DEVICES))
                    return
                if path.path != "/frame":
                    self.send(404, {})
                    return
                q = parse_qs(path.query)
                preview = q.get("preview", ["0"])[0] == "1"
                data, meta = agent.frame(q.get("camera", ["station"])[0], preview)
                self.send(
                    200,
                    data,
                    "image/jpeg" if preview else "image/png",
                    {"X-Frame": json.dumps(meta)},
                )
            except Exception as exc:
                self.send(409, dict(error=str(exc)))

        def do_POST(self):
            if not self.authorized():
                self.send(403, {})
                return
            try:
                size = int(self.headers.get("Content-Length", 0))
                if self.path != "/motion" or not 0 < size < 2048:
                    raise ValueError("request")
                d = json.loads(self.rfile.read(size))
                self.send(
                    200,
                    agent.motion(
                        d["action"], d.get("value", 0), d.get("confirmed") is True
                    ),
                )
            except Exception as exc:
                self.send(409, dict(error=str(exc)))

    server = ThreadingHTTPServer((host, port), Handler)
    try:
        server.serve_forever()
    finally:
        agent.close()
        server.server_close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--token-file", type=Path, required=True)
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=18980)
    a = p.parse_args()
    serve(a.host, a.port, a.token_file.read_text().strip(), Agent())
