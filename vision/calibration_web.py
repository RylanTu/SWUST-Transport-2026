"""放置和HSV两页调参面板，未请求动作时电机保持静止。"""

import argparse
import copy
import json
import math
from pathlib import Path
import secrets
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import parse_qs, urlparse
from saved_mapping import SavedMapping
from height_grasp import PUSH_MAX_MM
from placement_calibration import PlacementCalibration, header as placement_header

# 只保留放置和预览所需设置，忽略旧JSON键。
SPECS = {
    "center_u": (340, 0, 639, False),
    "center_v": (140, 0, 479, False),
    "ready_push_mm": (40, 0, PUSH_MAX_MM, True),
    "lift_max_mm": (135, 1, 135, True),
    "push_limit_mm": (PUSH_MAX_MM, 0, PUSH_MAX_MM, True),
}


def validate_settings(changes):
    result = {}
    for key, (default, low, high, integer) in SPECS.items():
        value = changes.get(key, default)
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
        ):
            raise ValueError(key + " 必须是有限数字")
        if not low <= value <= high or (integer and value != int(value)):
            raise ValueError(key + " 超出范围")
        result[key] = int(value) if integer else float(value)
    return result


from calibration_camera import CameraPanel
from calibration_motion import MotionPanel


class Panel(CameraPanel, MotionPanel):
    def __init__(self, settings_path, port="/dev/ttyUSB0"):
        self.settings_path = Path(settings_path)
        self.port = port
        self.lock = threading.RLock()
        self.motion_lock = threading.Lock()
        self.cancel = threading.Event()
        self.token = secrets.token_urlsafe(24)
        self.settings = validate_settings({})
        if self.settings_path.exists():
            saved = json.loads(self.settings_path.read_text())
            for key in ("ready_push_mm", "push_limit_mm"):
                if isinstance(saved.get(key), (int, float)):
                    saved[key] = min(saved[key], PUSH_MAX_MM)
            self.settings = validate_settings(saved)
        self.state = dict(
            version=None,
            busy=False,
            job=None,
            error=None,
            uncertain=False,
            push_mm=None,
            lift_mm=None,
            yaw_deg=None,
            claw="未知",
            events=[],
            camera="关闭",
            candidates=[],
            vision_mode="material",
            recognition_error=None,
        )
        self.camera_stop = threading.Event()
        self.camera_thread = None
        self.jpeg = None
        self.jpeg_at = 0
        self.raw_frame = None
        self.native_frame = None
        self.native_sequence = 0
        self.native_at = 0
        self.frozen = None
        self.workflow = SavedMapping(
            self.settings_path.with_name("calibration_workflow.json")
        )
        self.placement = PlacementCalibration(
            self.settings_path.with_name("placement_calibration.json")
        )
        self.state.update(arm_yaw_pwm=None, pose_ready=False, pose_source="网页估算")

    def event(self, text):
        with self.lock:
            self.state["events"].append(dict(time=time.strftime("%H:%M:%S"), text=text))
            self.state["events"] = self.state["events"][-40:]

    def snapshot(self):
        with self.lock:
            data = copy.deepcopy(self.state)
            data["settings"] = dict(self.settings)
            data["frame_age_seconds"] = (
                None if not self.jpeg_at else round(time.monotonic() - self.jpeg_at, 1)
            )
            data["placement"] = self.placement.snapshot()
            return data

    def save_placement_pose(self, data):
        if not self.motion_lock.acquire(False):
            raise ValueError("动作进行中，请等机械臂停稳再保存")
        try:
            with self.lock:
                if (
                    self.state["uncertain"]
                    or not self.state["pose_ready"]
                    or self.state["pose_source"] != "主控回报"
                ):
                    raise ValueError("先查询主控，确认推出、升降和旋转的实际姿态")
                pose = dict(
                    push_mm=self.state["push_mm"],
                    lift_mm=self.state["lift_mm"],
                    yaw_actual_deg=self.state["yaw_deg"],
                    confirmed=data.get("confirmed") is True,
                )
                if data.get("group") == "tray":
                    pose["pickup_lift_mm"] = self.state["lift_mm"]
                    pose["dropoff_lift_mm"] = data.get("dropoff_lift_mm")
            snapshot = self.placement.save_pose(
                data.get("group"), data.get("slot"), pose
            )
            self.event(
                "放置位实测值已保存：%s %s；下载 placement_parameters.c，替换 robot_config.h 的放置段并编译"
                % (data.get("group"), data.get("slot", ""))
            )
            return snapshot
        finally:
            self.motion_lock.release()


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class Handler(BaseHTTPRequestHandler):
    def send(self, status, data, kind="application/json; charset=utf-8", extra=None):
        if not isinstance(data, bytes):
            data = data.encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        for key, value in (extra or {}).items():
            self.send_header(key, value)
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = urlparse(self.path).path
        panel = self.server.panel
        try:
            if path in ("/", "/placement"):
                page = (
                    Path(__file__)
                    .with_name("placement_calibration.html")
                    .read_text(encoding="utf-8")
                    .replace("__TOKEN__", panel.token)
                )
                self.send(200, page, "text/html; charset=utf-8")
            elif path == "/placement_calibration_ui.js":
                self.send(
                    200,
                    Path(__file__)
                    .with_name("placement_calibration_ui.js")
                    .read_text(encoding="utf-8"),
                    "text/javascript; charset=utf-8",
                )
            elif path == "/threshold":
                self.send(
                    200,
                    Path(__file__)
                    .with_name("threshold_calibration.html")
                    .read_text(encoding="utf-8")
                    .replace("__TOKEN__", panel.token),
                    "text/html; charset=utf-8",
                )
            elif path == "/api/state":
                self.send(200, json.dumps(panel.snapshot(), ensure_ascii=False))
            elif path == "/snapshot.jpg":
                with panel.lock:
                    frozen = panel.frozen
                self.send(200, frozen, "image/jpeg") if frozen else self.send(404, "{}")
            elif path == "/threshold-preview.jpg":
                query = parse_qs(urlparse(self.path).query)
                preview = panel.threshold_preview(query.get("color", [""])[0])
                self.send(200, preview, "image/jpeg")
            elif path in (
                "/download/placement_parameters.c",
                "/download/placement_config.h",
            ):
                self.send(
                    200,
                    placement_header(panel.placement.snapshot()),
                    "text/plain; charset=utf-8",
                    {
                        "Content-Disposition": 'attachment; filename="placement_parameters.c"'
                    },
                )
            elif path == "/download/placement_calibration.json":
                self.send(
                    200,
                    json.dumps(
                        panel.placement.snapshot(), ensure_ascii=False, indent=2
                    ),
                    "application/json",
                    {
                        "Content-Disposition": 'attachment; filename="placement_calibration.json"'
                    },
                )
            elif path == "/stream":
                self.send_response(200)
                self.send_header(
                    "Content-Type", "multipart/x-mixed-replace; boundary=frame"
                )
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                while True:
                    with panel.lock:
                        jpg = panel.jpeg
                        active = panel.camera_thread and panel.camera_thread.is_alive()
                    if jpg:
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode()
                            + b"\r\n\r\n"
                            + jpg
                            + b"\r\n"
                        )
                    elif not active:
                        break
                    time.sleep(0.15)
            else:
                self.send(404, "{}")
        except (BrokenPipeError, ConnectionResetError):
            pass
        except (ValueError, OSError) as exc:
            self.send(409, json.dumps({"error": str(exc)}, ensure_ascii=False))

    def do_POST(self):
        panel = self.server.panel
        if self.headers.get("X-Calibration-Token") != panel.token:
            self.send(403, json.dumps({"error": "请求令牌无效"}))
            return
        if self.headers.get("Content-Type", "").split(";")[0] != "application/json":
            self.send(415, "{}")
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 8192:
                raise ValueError("请求大小无效")
            data = json.loads(self.rfile.read(size).decode("utf-8"))
            if not isinstance(data, dict):
                raise ValueError("请求无效")
            path = urlparse(self.path).path
            if path == "/api/freeze":
                self.send(200, json.dumps(panel.freeze()))
                return
            elif path == "/api/color-threshold":
                self.send(
                    200, json.dumps(panel.color_threshold(data), ensure_ascii=False)
                )
                return
            elif path == "/api/color-preview":
                self.send(
                    200,
                    panel.threshold_preview(data.get("color"), data.get("bands")),
                    "image/jpeg",
                )
                return
            elif path == "/api/placement":
                self.send(
                    200, json.dumps(panel.save_placement_pose(data), ensure_ascii=False)
                )
                return
            elif path == "/api/vision-mode":
                panel.set_vision_mode(data.get("mode"))
            elif path == "/api/camera":
                if data.get("start") is True:
                    panel.start_camera()
                elif data.get("start") is False:
                    panel.stop_camera()
                else:
                    raise ValueError("相机操作无效")
            elif path == "/api/action":
                panel.start_job(data.get("action"), data.get("value"))
            elif path == "/api/cancel":
                panel.cancel.set()
            else:
                self.send(404, "{}")
                return
            self.send(200, '{"ok":true}')
        except (ValueError, KeyError) as exc:
            self.send(409, json.dumps({"error": str(exc)}, ensure_ascii=False))
        except Exception as exc:
            self.send(500, json.dumps({"error": str(exc)}, ensure_ascii=False))

    def log_message(self, *args):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--http-port", type=int, default=8888)
    parser.add_argument("--serial-port", default="/dev/ttyUSB0")
    parser.add_argument(
        "--settings",
        default=str(Path(__file__).with_name("raw_calibration_settings.json")),
    )
    args = parser.parse_args()
    server = Server((args.host, args.http_port), Handler)
    server.panel = Panel(args.settings, args.serial_port)

    def stop_server(signum, frame):
        # 停止服务须在服务线程外执行；取消后续步骤，但等待已发指令完成回复。

        server.panel.cancel.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, stop_server)
    signal.signal(signal.SIGINT, stop_server)
    print(
        "Calibration web listening on port %d; camera/motors idle until requested"
        % args.http_port,
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.panel.cancel.set()
        server.panel.stop_camera()
        if server.panel.motion_lock.acquire(timeout=35):
            server.panel.motion_lock.release()
        server.server_close()


if __name__ == "__main__":
    main()
