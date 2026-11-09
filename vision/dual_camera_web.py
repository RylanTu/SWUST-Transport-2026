from camera_bindings import CAMERA_SIZES
"""电脑端双相机标定上位机：管理图像、标定数据和人工触发的动作。

界面状态锁与任务锁分离，预览轮询不能重复提交运动；动作由 Jetson 串行执行。
"""

import argparse
import copy
import json
import math
import secrets
import threading
import time
import uuid
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import Request, urlopen
from urllib.parse import urlparse, parse_qs
import cv2
import numpy as np
from dual_camera_model import CalibrationModel, grip_feature
from station_precision import locate
from calibration_runtime import REVISION, check_context, physical_verified


class Panel:
    def __init__(self, agent_url, token, path):
        self.url = agent_url.rstrip("/")
        self.token = token
        self.ui_token = secrets.token_urlsafe(24)
        self.model = CalibrationModel(path)
        from motion_calibration import MotionCalibration
        self.advanced = MotionCalibration(Path(path).with_name('motion_calibration.json'))
        self.advanced_state = self.advanced.snapshot()
        self.advanced_frozen = None
        self.advanced_image = None
        self.lock = threading.RLock()
        self.job_lock = threading.Lock()
        self.frozen = {}
        self.previews = {}
        self.state = dict(
            busy=False,
            progress="",
            error=None,
            result=None,
            pose=None,
            agent_online=None,
            agent_error=None,
        )

    def remote(self, path, data=None):
        request = Request(
            self.url + path,
            data=None if data is None else json.dumps(data).encode(),
            headers={
                "Authorization": "Bearer " + self.token,
                "Content-Type": "application/json",
            },
        )
        try:
            with urlopen(request, timeout=(65 if path == "/trial" else 35) if data is not None else 10) as r:
                result = (r.read(), dict(r.headers))
                with self.lock:
                    self.state.update(agent_online=True, agent_error=None)
                return result
        except Exception as exc:
            with self.lock:
                self.state.update(agent_online=False, agent_error=str(exc))
            if hasattr(exc, "read"):
                try:
                    raise ValueError(
                        json.loads(exc.read()).get("error", "Jetson请求失败")
                    ) from None
                except (json.JSONDecodeError, AttributeError):
                    pass
            raise ValueError("Jetson请求失败：" + str(exc)) from None

    def frame(self, role):
        raw, headers = self.remote("/frame?camera=" + role)
        im = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if im is None or im.shape[1::-1] != CAMERA_SIZES[role]:
            raise ValueError("原图尺寸与相机角色不符")
        meta = json.loads(headers["X-Frame"])
        binding = self.model.profile(role).get("device_binding")
        actual = {k: meta[k] for k in ("device", "card", "size")}
        if binding and binding != actual:
            raise ValueError(
                "相机设备或模式与已有标定不同，请先清除该相机镜头数据后重标"
            )
        return im, meta

    def snapshot(self):
        with self.lock:
            s = copy.deepcopy(self.state)
            s["calibration"] = self.model.snapshot()
            # 只公布任务结束后的完整标定状态，避免拟合过程中读到半更新字典。
            s['advanced'] = copy.deepcopy(self.advanced_state)
            s["frozen"] = {
                k: dict(id=v["id"], space=v["space"], meta=v["meta"])
                for k, v in self.frozen.items()
            }
            return s

    def preview(self, role):
        if self.state["busy"]:
            if role in self.previews:
                return self.previews[role]
            raise ValueError("采样中，请稍候")
        data, _ = self.remote("/frame?camera=" + role + "&preview=1")
        self.previews[role] = data
        return data

    def advanced_preview(self, role):
        if role not in ('station', 'gripper'):
            raise ValueError('相机角色无效')
        key = 'advanced_'+role
        if self.state['busy']:
            if key not in self.previews:
                raise ValueError('采样中，请稍候')
            return self.previews[key]
        data, _ = self.remote('/frame?camera='+role+'&preview=1&native=1')
        self.previews[key] = data
        return data

    def motion(self, action, value, confirmed):
        raw, _ = self.remote(
            "/motion", dict(action=action, value=value, confirmed=confirmed)
        )
        result = json.loads(raw)
        with self.lock:
            self.state["pose"] = result
        return result

    def observe(self, role, data, count):
        if role == "gripper" and not data.get("anchor"):
            raise ValueError("先冻结画面并点击真实物块顶面，作为候选锚点")
        samples = []
        last_seq = None
        for i in range(count):
            with self.lock:
                self.state["progress"] = "采集新帧 %d/%d" % (i + 1, count)
            raw, meta = self.frame(role)
            if meta["sequence"] == last_seq:
                raise ValueError("相机返回重复帧，未把旧图用于标定")
            last_seq = meta["sequence"]
            frame, space = self.model.correct(role, raw)
            f = (
                locate(frame)
                if role == "station"
                else grip_feature(frame, data.get("color", "1"), data.get("anchor"))
            )
            if f is None:
                raise ValueError(
                    "未检出目标：三圆应完整；夹爪先选颜色并点击真实物块顶面"
                )
            samples.append(
                [f["u"], f["v"]] + ([f["line_angle_deg"]] if role == "station" else [])
            )
        a = np.asarray(samples, float)
        if np.max(np.ptp(a[:, :2], axis=0)) > 2:
            raise ValueError("目标不稳定，请停稳再采集")
        median = np.median(a, axis=0)
        feature = dict(u=float(median[0]), v=float(median[1]))
        if role == "station":
            feature["line_angle_deg"] = float(median[2])
        feature["std_px"] = a[:, :2].std(axis=0).tolist()
        feature["frames"] = count
        pose = self.motion("query", 0, False)
        if role == "gripper":
            if not pose.get("ready"):
                raise ValueError("夹爪基准采样前先建立准备位并查询姿态")
            if abs(pose["lift_mm"] - float(data["height"])) > 0.1:
                raise ValueError("填写的观察升降值与主控姿态不一致")
        obs = self.model.observation(
            role,
            feature,
            pose,
            float(data.get("height", 0)),
            data.get("region", "middle"),
        )
        target = float(data.get("target_height", -1))
        if not math.isfinite(target) or not 0 <= target <= 400:
            raise ValueError("填写目标面离地高度0～400 mm")
        obs["target_height_mm"] = target
        return obs

    def execute(self, action, data):
        if action.startswith('advanced_'):
            from motion_calibration_panel import execute
            return execute(self, action[len('advanced_'):], data)
        role = data.get("camera", "station")
        self.model.profile(role)
        if action == "freeze":
            raw, meta = self.frame(role)
            frame, space = self.model.correct(role, raw)
            self.frozen[role] = dict(
                id=uuid.uuid4().hex, raw=raw, frame=frame, space=space, meta=meta
            )
            return dict(space=space, id=self.frozen[role]["id"])
        if action == "paper":
            return self.model.paper(role, data["square"], data["spacing"])
        if action == "chess":
            frame, meta = self.frame(role)
            result = self.model.add_chess(role, frame)
            self.model.profile(role)["device_binding"] = {
                k: meta[k] for k in ("device", "card", "size")
            }
            self.model.save()
            return result
        if action == "lens_fit":
            result = self.model.fit_lens(role)
            self.frozen.pop(role, None)
            return result
        if action == "reset":
            self.model.reset(role, data["kind"])
            self.frozen.pop(role, None)
            return dict(reset=True)
        if action == "point":
            frozen = self.frozen.get(role)
            if not frozen or frozen["id"] != data.get("frame_id"):
                raise ValueError("冻结图已变化，请重新点击")
            p = self.model.profile(role)
            ids = {r.get("frame_id") for r in p["points"].values()}
            if ids and ids != {frozen["id"]}:
                raise ValueError("15点必须在同一张冻结图录入；若换图，请先清除点阵")
            plane_height = float(data.get("plane_height", 0))
            if not math.isfinite(plane_height) or not 0 <= plane_height <= 400:
                raise ValueError("板面离地高度范围0～400 mm")
            result = self.model.record_point(
                role, frozen["frame"], data["point"], float(data["u"]), float(data["v"])
            )
            result["frame_id"] = frozen["id"]
            p["plane_height_mm"] = plane_height
            self.model.save()
            return result
        if action == "plane_fit":
            return self.model.fit_plane(role)
        if action in ("reference", "base", "gain", "suggest"):
            obs = self.observe(role, data, 30 if action == "reference" else 5)
            if action == "reference":
                self.model.reference(role, obs)
                return obs
            if action == "base":
                self.model.profile(role)["base"] = obs
                self.model.save()
                return obs
            if action == "suggest":
                p = self.model.profile(role)
                reference = p["reference"]
                if (
                    not reference
                    or reference["height_mm"] != obs["height_mm"]
                    or reference.get("space") != obs.get("space")
                ):
                    raise ValueError("先在当前观察高度记录目标基准")
                axes = ("forward", "lateral") if role == "station" else ("push", "yaw")
                group = p["gains"].get(obs["region"], {})
                if not all(a in group for a in axes):
                    raise ValueError("请先测齐当前区域全部轴向比例")
                matrix = check_context(p, obs, role)
                keys = ("u", "v")
                error = np.array(
                    [obs["feature"][k] - reference["feature"][k] for k in keys]
                )
                step = np.linalg.solve(matrix, -error)
                scale = 1.0
                for axis, value in zip(axes, step):
                    limit = (3 if axis == "yaw" else 40) if role == "station" else 5
                    if abs(value) > limit:
                        scale = min(scale, limit / abs(value))
                return dict(
                    observation=obs,
                    error=error.tolist(),
                    suggested={a: float(v * scale) for a, v in zip(axes, step)},
                    motion_sent=False,
                    units="平移mm；旋转degree；仅建议，不自动移动",
                )
            return self.model.gain(role, obs, data["axis"], float(data["actual"]))
        if action == "motion":
            return self.motion(
                data["motion"], data.get("value", 0), data.get("confirmed") is True
            )
        if action == "trial":
            p = self.model.profile(role)
            error = float(data["error_mm"])
            if not math.isfinite(error) or error < 0:
                raise ValueError("填写实测残差mm，须为非负数")
            record = dict(
                error_mm=error,
                success=data.get("success") is True,
                kind=data.get("kind", "static"),
                note=str(data.get("note", ""))[:180],
            )
            if record["kind"] not in ("static", "clockwise", "counterclockwise"):
                raise ValueError("验收类别无效")
            point = int(data["point_id"])
            repeat = int(data["repeat"])
            if not 1 <= point <= (5 if role == "station" else 9) or repeat not in (
                1,
                2,
            ):
                raise ValueError("验收点号或轮次无效")
            obs = self.observe(role, data, 5)
            check_context(p, obs, role)
            record.update(point_id=point, repeat=repeat, observation=obs)
            p["validations"] = [
                r
                for r in p["validations"]
                if (r.get("point_id"), r.get("repeat"), r["kind"])
                != (point, repeat, record["kind"])
            ]
            p["validations"].append(record)
            self.model.save()
            return record
        if action == "export":
            result = copy.deepcopy(self.model.data)
            result["mount_revision"] = REVISION
            for name, p in result["profiles"].items():
                axes = ("forward", "lateral") if name == "station" else ("push", "yaw")
                p["region_matrices"] = {}
                for region, g in p["gains"].items():
                    if all(a in g for a in axes):
                        matrix = np.column_stack([g[a]["column"] for a in axes])
                        condition = float(np.linalg.cond(matrix))
                        if math.isfinite(condition) and condition < 500:
                            p["region_matrices"][region] = matrix.tolist()
                p["physical_verified"] = physical_verified(p, name)
                p["ready_for_integration"] = bool(
                    p["lens"]
                    and p["plane"]
                    and p["plane"]["validated"]
                    and p["reference"]
                    and p["region_matrices"]
                    and p["physical_verified"]
                )
                p["optics_verified"] = bool(p["lens"])
                p["distance_verified"] = bool(p["plane"] and p["plane"]["validated"])
                p["method"] = "local_image_jacobian"
                p["scope"] = (
                    "仅已验证的观察高度、目标平面高度和工作区域；非全行程地面映射"
                )
                p["dynamic_verified"] = False
                p["coordinate_space"] = (
                    "undistorted_native" if p["lens"] else "raw_native"
                )
                p["board_coordinates_are_motor_commands"] = False
                p["samples_count"] = len(p.pop("samples"))
            target = self.model.path.with_name("dual_camera_parameters.json")
            target.write_text(
                json.dumps(result, ensure_ascii=False, indent=2), encoding="utf8"
            )
            return dict(file=str(target))
        raise ValueError("操作无效")

    def start(self, action, data):
        if not self.job_lock.acquire(False):
            raise ValueError("已有采样或动作执行中")
        with self.lock:
            self.state.update(busy=True, error=None, result=None, progress=action)

        def work():
            try:
                result = self.execute(action, data)
                with self.lock:
                    self.state["result"] = result
            except Exception as exc:
                with self.lock:
                    self.state["error"] = str(exc)
            finally:
                with self.lock:
                    self.advanced_state = self.advanced.snapshot()
                    self.state.update(busy=False, progress="完成")
                self.job_lock.release()

        threading.Thread(target=work, daemon=True).start()


def make_server(host, port, panel):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, code, data, kind="application/json; charset=utf-8"):
            if not isinstance(data, bytes):
                data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            try:
                u = urlparse(self.path)
                q = parse_qs(u.query)
                if u.path in ('/advanced', '/advanced.js', '/advanced.jpg', '/advanced-export'):
                    if u.path == '/advanced':
                        self.send(200, Path(__file__).with_name('motion_calibration.html').read_text(encoding='utf8').replace('__TOKEN__', panel.ui_token).encode(), 'text/html; charset=utf-8')
                    elif u.path == '/advanced.js':
                        self.send(200, Path(__file__).with_name('motion_calibration.js').read_bytes(), 'text/javascript')
                    elif u.path == '/advanced.jpg':
                        if not panel.advanced_image:
                            raise ValueError('先冻结棋盘')
                        self.send(200, panel.advanced_image, 'image/jpeg')
                    else:
                        kind = q.get('kind', [''])[0]
                        if kind not in ('dynamic', 'held', 'local'):
                            raise ValueError('未知配置类型')
                        name = {'dynamic': 'dynamic_pick_calibration.json', 'held': 'held_station_calibration.json', 'local': 'gripper_local_mapping.json'}[kind]
                        self.send(200, panel.advanced.path.with_name(name).read_bytes())
                elif u.path == "/":
                    s = (
                        Path(__file__)
                        .with_name("dual_camera_calibration.html")
                        .read_text(encoding="utf8")
                        .replace("__TOKEN__", panel.ui_token)
                    )
                    self.send(200, s.encode(), "text/html; charset=utf-8")
                elif u.path == "/ui.js":
                    self.send(
                        200,
                        Path(__file__)
                        .with_name("dual_camera_calibration.js")
                        .read_bytes(),
                        "text/javascript",
                    )
                elif u.path == "/health":
                    self.send(200,dict(version='unified-calibration-v1',agent=panel.url))
                elif u.path == "/api/state":
                    self.send(200, panel.snapshot())
                elif u.path == "/preview.jpg":
                    self.send(
                        200,
                        (panel.advanced_preview(q.get('camera', ['station'])[0])
                         if q.get('native', ['0'])[0] == '1'
                         else panel.preview(q.get("camera", ["station"])[0])),
                        "image/jpeg",
                    )
                elif u.path == "/frozen.png":
                    f = panel.frozen[q["camera"][0]]
                    ok, png = cv2.imencode(".png", f["frame"])
                    self.send(200, png.tobytes(), "image/png")
                elif u.path == "/download.json":
                    p = panel.model.path.with_name("dual_camera_parameters.json")
                    if not p.exists():
                        raise ValueError("先点击生成导出配置")
                    self.send(200, p.read_bytes())
                elif u.path == "/combined-targets.pdf":
                    self.send(
                        200,
                        (
                            Path(__file__).resolve().parents[1]
                            / "output/pdf/calibration_combined_A4.pdf"
                        ).read_bytes(),
                        "application/pdf",
                    )
                elif u.path == "/ring-targets.pdf":
                    self.send(
                        200,
                        (
                            Path(__file__).resolve().parents[1]
                            / "output/pdf/calibration_rings_v2.pdf"
                        ).read_bytes(),
                        "application/pdf",
                    )
                elif u.path in ("/targets.pdf", "/guide.pdf"):
                    name = "targets" if u.path == "/targets.pdf" else "guide"
                    self.send(
                        200,
                        (
                            Path(__file__).resolve().parents[1]
                            / "output/pdf"
                            / ("calibration_two_cameras_A4_" + name + ".pdf")
                        ).read_bytes(),
                        "application/pdf",
                    )
                else:
                    self.send(404, {})
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as exc:
                self.send(409, dict(error=str(exc)))

        def do_POST(self):
            if self.headers.get("X-Calibration-Token") != panel.ui_token:
                self.send(403, {})
                return
            try:
                size = int(self.headers.get("Content-Length", 0))
                if self.path != "/api/action" or not 0 < size <= 65536:
                    raise ValueError("请求无效")
                d = json.loads(self.rfile.read(size))
                action=d.pop("action")
                if action == "advanced_workflow_cancel":
                    panel.remote('/cancel', {})  # 取消不排在耗时试抓任务后面。
                else:
                    panel.start(action, d)
                self.send(202, dict(ok=True))
            except Exception as exc:
                self.send(409, dict(error=str(exc)))

    return ThreadingHTTPServer((host, port), Handler)


def serve(host, port, panel):
    server = make_server(host, port, panel)
    try:
        server.serve_forever()
    finally:
        server.server_close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8890)
    p.add_argument("--agent", default="http://192.168.137.168:18980")
    p.add_argument("--token-file", type=Path, required=True)
    p.add_argument(
        "--data",
        type=Path,
        default=Path(__file__).resolve().parents[1]
        / "output/two-camera-calibration-20261029/calibration.json",
    )
    a = p.parse_args()
    serve(a.host, a.port, Panel(a.agent, a.token_file.read_text().strip(), a.data))
