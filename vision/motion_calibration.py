"""随动手眼与持料三圆标定。仅计算、保存，不发运动指令。

所有长度为毫米。棋盘原点是标记角内侧第一个角点，X沿9角点边，Y沿6角点边。
棋盘固定水平，base_board=[X,Y,Z,绕基座Z角]必须用尺实测；不能把纸中心当原点。
训练点只拟合，V点只验收。改设置、增删样本都会删除旧导出，避免误用旧版本。
"""

import copy
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
from dual_camera_model import CalibrationModel
from dynamic_pick_service import Geometry, DynamicPickService
from dynamic_grasp import pixel_to_base
from held_station_profile import load_held_station

REVISION = "guide-forward-25-v1"
# OpenCV缩放按像素中心对齐：u_work=(u_native+0.5)*scale-0.5+padding。
# 必须与station_undistort的逆变换一致，不能只缩放焦距并加2像素留边。
WORKING = np.array([
    [1 / 2.25, 0, -240 / 2.25 + (1 / 2.25 - 1) / 2],
    [0, 1 / 2.25, (1 / 2.25 - 1) / 2],
    [0, 0, 1.0],
])


def finite(value, shape=None):
    a = np.asarray(value, float)
    if not np.isfinite(a).all() or (shape is not None and a.shape != shape):
        raise ValueError("数值缺失、非有限或维度不正确")
    return a


def board_points(square):
    if square not in (10, 20):
        raise ValueError("配套棋盘方格边长只能为10或20 mm；打印须100%原尺寸")
    obj = np.zeros((54, 3), np.float32)
    obj[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) * square
    return obj


def corners(frame, reverse=False):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if hasattr(cv2, "findChessboardCornersSB"):
        ok, p = cv2.findChessboardCornersSB(gray, (9, 6))
    else:
        ok, p = cv2.findChessboardCorners(gray, (9, 6))
        if ok:
            p = cv2.cornerSubPix(
                gray,
                p,
                (7, 7),
                (-1, -1),
                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001),
            )
    if not ok:
        raise ValueError("没有完整9×6角点，检查纸张平整、清晰度和全幅可见性")
    p = p.reshape(-1, 2)
    return p[::-1] if reverse else p


def rigid(xyz_yaw):
    x, y, z, yaw = finite(xyz_yaw, (4,))
    co, si = np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))
    return np.array([[co, -si, 0, x], [si, co, 0, y], [0, 0, 1, z], [0, 0, 0, 1.0]])


def digest(data):
    return hashlib.sha256(
        json.dumps(data, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()


class MotionCalibration:
    def __init__(self, path):
        self.path = Path(path)
        self.lenses = CalibrationModel(self.path.with_name("motion_lenses.json"))
        if not self.lenses.path.exists():
            self.lenses.profile("station")["size"] = [1920, 1080]
        self.data = (
            json.loads(self.path.read_text(encoding="utf8"))
            if self.path.exists()
            else dict(
                version=1,
                settings={},
                hand=[],
                held=[],
                reference=None,
                evidence={},
                reports={},
            )
        )
        if self.data.get("version") != 1:
            raise ValueError("不支持的动态标定草稿版本")

    def invalidate(self):
        self.data["reports"] = {}
        for name in ("dynamic_pick_calibration.json", "held_station_calibration.json"):
            self.path.with_name(name).unlink(missing_ok=True)

    def save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp = self.path.with_suffix(".tmp")
        temp.write_text(
            json.dumps(self.data, ensure_ascii=False, indent=2, allow_nan=False),
            encoding="utf8",
        )
        temp.replace(self.path)

    def snapshot(self):
        d = copy.deepcopy(self.data)
        d["hand"] = [
            {k: v for k, v in row.items() if k != "pixels"} for row in d["hand"]
        ]
        d["lenses"] = self.lenses.snapshot()
        d["exports"] = [
            n
            for n in ("dynamic_pick_calibration.json", "held_station_calibration.json")
            if self.path.with_name(n).exists()
        ]
        return d

    def configure(self, settings):
        """几何参数变动后清空关联样本，禁止旧观测配新棋盘位置。"""
        finite(
            [settings[k] for k in ("base_radius_mm", "home_grip_z_mm", "yaw_zero_deg")],
            (3,),
        )
        finite(settings["base_board"], (4,))
        if settings["yaw_sign"] not in (-1, 1):
            raise ValueError("回转正向只能填1或-1")
        board_points(settings["square_mm"])
        if self.data["settings"] != settings:
            self.invalidate()
            self.data.update(
                settings=copy.deepcopy(settings),
                hand=[],
                held=[],
                reference=None,
                evidence={},
            )
        self.save()

    def lens_changed(self, role):
        self.invalidate()
        if role == "gripper":
            self.data["hand"] = []
        else:
            self.data.update(held=[], reference=None)
        self.save()

    def lens(self, role):
        p = self.lenses.profile(role)
        if not p["lens"] or not p.get("device_binding"):
            raise ValueError("先采集并拟合该相机镜头；需要固定设备绑定")
        return p, finite(p["lens"]["matrix"], (3, 3)), finite(p["lens"]["distortion"])

    def binding(self, role, meta):
        p = self.lenses.profile(role)
        actual = {k: meta[k] for k in ("device", "card", "size")}
        if actual["size"] != p["size"]:
            raise ValueError("相机分辨率不一致")
        if p.get("device_binding") and p["device_binding"] != actual:
            raise ValueError("相机设备已变化，请清除该镜头后重新标定")
        p["device_binding"] = actual

    def add_hand(self, pixels, pose, meta, validation=False):
        self.lens("gripper")
        self.binding("gripper", meta)
        finite(pixels, (54, 2))
        finite(pose, (3,))
        if not self.data["settings"]:
            raise ValueError("先保存棋盘位置和机械几何")
        if any(
            np.linalg.norm(np.asarray(r["pose"]) - pose) < 2 for r in self.data["hand"]
        ):
            raise ValueError("此姿态与已有样本过近，不能复用训练姿态当独立验收")
        self.invalidate()
        self.data["hand"].append(
            dict(
                pixels=np.asarray(pixels).tolist(),
                pose=list(pose),
                validation=bool(validation),
                frame=meta,
            )
        )
        self.save()

    def fit_hand(self):
        p, k, dist = self.lens("gripper")
        s = self.data["settings"]
        train = [r for r in self.data["hand"] if not r["validation"]]
        valid = [r for r in self.data["hand"] if r["validation"]]
        if len(train) < 8 or len(valid) < 4:
            raise ValueError("需要至少8个训练姿态和4个不同的独立验收姿态")
        spread = np.ptp([r["pose"] for r in train], axis=0)
        if np.any(spread < [20, 20, 15]):
            raise ValueError("训练跨度不足：前推/升降至少20mm，回转至少15°")
        obj = board_points(s["square_mm"])
        base_board = rigid(s["base_board"])
        config = dict(s, camera_matrix=k, distortion=dist, tool_from_camera=np.eye(4))
        g = Geometry(config)
        transforms = []
        for row in train:
            ok, rv, tv = cv2.solvePnP(obj, finite(row["pixels"], (54, 2)), k, dist)
            if not ok or tv[2, 0] <= 0:
                raise ValueError("棋盘位姿求解失败")
            cb = np.eye(4)
            cb[:3, :3] = cv2.Rodrigues(rv)[0]
            cb[:3, 3] = tv.ravel()
            transforms.append(
                np.linalg.inv(g.tool(row["pose"]))
                .dot(base_board)
                .dot(np.linalg.inv(cb))
            )
        mean = np.mean(transforms, axis=0)
        u, _, vt = np.linalg.svd(mean[:3, :3])
        rotation = u.dot(np.diag([1, 1, np.linalg.det(u.dot(vt))])).dot(vt)
        transform = np.eye(4)
        transform[:3, :3] = rotation
        transform[:3, 3] = mean[:3, 3]
        config["tool_from_camera"] = transform
        g = Geometry(config)
        expected = (base_board.dot(np.c_[obj, np.ones(len(obj))].T)).T[:, :3]
        errors = []
        for row in valid:
            uv = cv2.undistortPoints(
                finite(row["pixels"]).reshape(-1, 1, 2), k, dist, P=k
            ).reshape(-1, 2)
            actual = np.array(
                [
                    pixel_to_base(v, k, g.camera(row["pose"]), s["base_board"][2])
                    for v in uv
                ]
            )
            errors.extend(np.linalg.norm(actual - expected, axis=1).tolist())
        report = dict(
            max_mm=max(errors),
            rms_mm=float(np.sqrt(np.mean(np.square(errors)))),
            train=len(train),
            validation=len(valid),
            tool_from_camera=transform.tolist(),
            passed=max(errors) <= 2.0,
            lens_digest=digest(p),
        )
        self.data["reports"]["hand"] = report
        self.save()
        return report

    def held_reference(self, center, yaw, imu, meta):
        self.lens("station")
        self.binding("station", meta)
        finite(center, (2,))
        finite([yaw, imu], (2,))
        if np.any(np.asarray(center) < 0) or np.any(np.asarray(center) > [639, 479]):
            raise ValueError("目标超出三圆工作视图")
        self.invalidate()
        self.data.update(
            reference=dict(
                center=list(center), yaw=float(yaw), imu=float(imu), frame=meta
            ),
            held=[],
        )
        self.save()

    def add_held(self, center, actual_mm, yaw, imu, meta, validation=False, override_imu=False):
        self.binding("station", meta)
        ref = self.data["reference"]
        if ref is None:
            raise ValueError("先把车停在标准位置、夹起首件，记录持料基准")
        finite(center, (2,))
        finite(actual_mm, (2,))
        finite([yaw, imu], (2,))
        imu_error = (imu - ref["imu"] + 180) % 360 - 180
        if abs(yaw - ref["yaw"]) > 0.3 or (abs(imu_error) > 0.3 and not override_imu):
            raise ValueError("回转角或车头角变化超过0.3°，平移样本不能混入旋转")
        if np.linalg.norm(actual_mm) < 5 or np.linalg.norm(actual_mm) > 60:
            raise ValueError("相对标准位置的实测位移须在5～60mm内")
        if any(
            np.linalg.norm(np.array(r["mm"]) - actual_mm) < 2 for r in self.data["held"]
        ):
            raise ValueError("位移与已有样本过近；独立验收要用新位置")
        self.invalidate()
        self.data["held"].append(
            dict(
                center=list(center),
                mm=list(actual_mm),
                validation=bool(validation),
                frame=meta,
                yaw_deg=float(yaw), imu_yaw_deg=float(imu),
                imu_delta_deg=float(imu_error),
                imu_check_overridden=bool(override_imu),
            )
        )
        self.save()

    def fit_held(self):
        self.lens("station")
        ref = self.data["reference"]
        train = [r for r in self.data["held"] if not r["validation"]]
        valid = [r for r in self.data["held"] if r["validation"]]
        if not ref or len(train) < 4 or len(valid) < 3:
            raise ValueError("需要前后左右至少4个训练点和3个独立验收点")
        x = finite([r["mm"] for r in train])
        if (
            np.linalg.matrix_rank(x) < 2
            or np.linalg.cond(x) > 10
            or np.any(x.min(axis=0) >= 0)
            or np.any(x.max(axis=0) <= 0)
        ):
            raise ValueError("训练点须覆盖前、后、左、右两个轴的正负方向")
        y = finite([r["center"] for r in train]) - ref["center"]
        # Jetson 旧版 NumPy 需要数值阈值；与新版默认规则一致。
        j = np.linalg.lstsq(x, y, rcond=np.finfo(float).eps * max(x.shape))[0].T
        if np.linalg.cond(j) > 100:
            raise ValueError("位移映射退化，请核对单位和相机方向")
        mapping = -np.linalg.inv(j)  # 像素变化对应离开基准的动作，修正动作取反。
        errors = [
            float(
                np.linalg.norm(
                    mapping.dot(np.array(r["center"]) - ref["center"]) + r["mm"]
                )
            )
            for r in valid
        ]
        report = dict(
            mapping=mapping.tolist(),
            max_mm=max(errors),
            validation=len(valid),
            passed=max(errors) <= 2.0,
            lens_digest=digest(self.lenses.profile("station")),
        )
        self.data["reports"]["held"] = report
        self.save()
        return report

    def record_evidence(self, evidence):
        """保存测量记录，不提供任意设置validated的接口。最终由export重新验收。"""
        json.dumps(evidence, allow_nan=False)
        self.invalidate()
        self.data["evidence"] = copy.deepcopy(evidence)
        self.save()

    def dynamic_config(self, trial=False, indexed=False):
        report = self.fit_hand()
        if not report["passed"]:
            raise ValueError("独立手眼误差大于2mm")
        p, k, dist = self.lens("gripper")
        e, s = self.data["evidence"], self.data["settings"]
        if len(str(e.get("measurement_note", "")).strip()) < 8:
            raise ValueError("填写测量日期、方法及记录/视频编号")
        timing = e["timing_samples_seconds"]
        measured = {}
        for key in (
            "camera_latency_seconds",
            "feedback_latency_seconds",
            "command_latency_seconds",
            "encoder_latency_seconds",
            "close_seconds",
        ):
            values = finite(timing[key])
            if values.ndim != 1 or len(values) < 5 or np.any(values < 0):
                raise ValueError(key + "需要至少5次真实测量（秒）")
            upper = 0.4 if key == "close_seconds" else 0.1
            if max(values) > upper:
                raise ValueError(key + "超过运行时允许范围")
            measured[key] = float(
                np.max(values) if key == "close_seconds" else np.median(values)
            )
        bounds = finite(e["validated_joint_box"], (3, 2))
        if (
            np.any(bounds[:, 1] <= bounds[:, 0])
            or np.any(bounds[:, 0] < [1 if indexed else 25, 0, 0])
            or np.any(bounds[:, 1] > [190, 135, 360])
        ):
            raise ValueError("关节验证盒超出已支持机械范围")
        if (
            not e.get("sweep_record")
            or not e.get("sweep_clear_with_material_and_camera") is True
        ):
            raise ValueError("须记录携带物块及相机的全关节盒扫掠检查")
        material = e["materials"]
        if set(material) != set("123456"):
            raise ValueError("请填写全部6种物料的顶面高度、夹持高度及顶面半径")
        for m in material.values():
            top, grasp, radius = finite(
                [m["top_z_mm"], m["grasp_z_mm"], m["top_radius_mm"]], (3,)
            )
            if not 0 <= grasp <= top or radius <= 0:
                raise ValueError("物料尺寸无效")
            lift = s["home_grip_z_mm"] - grasp
            if not bounds[1, 0] <= lift <= bounds[1, 1]:
                raise ValueError("夹持高度超出已验证升降范围")
        trials = e["capture_trials"]
        if not trial and (len(trials) < 10 or any(
            r.get("success") is not True or not r.get("record") for r in trials
        )):
            raise ValueError("至少10次有记录的成功夹持验收，失败需修正后重新验收")
        if not trial and not {"moving", "stopped"}.issubset({r.get("condition") for r in trials}):
            raise ValueError("夹持验收须同时包含转动与间歇停止工况")
        config = json.loads(
            Path(__file__)
            .with_name("dynamic_pick_calibration.example.json")
            .read_text(encoding="utf8")
        )
        config.pop("_说明", None)
        config.update(
            {
                key: s[key]
                for key in (
                    "base_radius_mm",
                    "home_grip_z_mm",
                    "yaw_zero_deg",
                    "yaw_sign",
                )
            }
        )
        config.update(
            camera_matrix=k.tolist(),
            distortion=dist.tolist(),
            image_size=p["size"],
            tool_from_camera=report["tool_from_camera"],
            validated_joint_box=bounds.tolist(),
            materials=material,
        )
        config.update(
            {key: value for key, value in measured.items() if key != "close_seconds"}
        )
        config["limits"]["close_seconds"] = measured["close_seconds"]
        config["limits"]["max_prediction"] = max(0.4, 0.12 + measured["close_seconds"])
        config.update(
            hand_eye_validated=True,
            timing_validated=True,
            swept_volume_validated=True,
            capture_validated=not trial,
            calibration_trial=trial,
        )
        # 实测时序波动转成最坏位置预算；不能平均延迟合格却忽略自动曝光抖动。
        jitter = sum(
            float(np.ptp(timing[key])) for key in measured if key != "close_seconds"
        )
        speed = float(finite(e["maximum_tested_target_speed_mm_s"]))
        if (
            speed <= 0
            or speed > 500
            or report["max_mm"] + jitter * speed > config["limits"]["capture_error"]
        ):
            raise ValueError(
                "手眼误差+时序抖动位置误差超过2mm；改善曝光/时序或降低实测速度范围"
            )
        config["limits"]["max_target_speed"] = speed
        config["calibration_report"] = dict(
            hand=report, evidence=e, binding=p["device_binding"]
        )
        if indexed:
            from indexed_pick_calibration import build
            config['indexed_search'] = build(self, config)
            config['pick_strategy'] = 'indexed_stop_v5'
        DynamicPickService(None, None, config, calibration_trial=trial).load()
        return config

    def export(self, kind):
        if kind == "dynamic":
            config = self.dynamic_config(indexed=True)
            name = "dynamic_pick_calibration.json"
        elif kind == "held":
            report = self.fit_held()
            if not report["passed"]:
                raise ValueError("持料独立验收误差大于2mm")
            p, k, dist = self.lens("station")
            ref = self.data["reference"]
            config = dict(
                validated=True,
                mount_revision=REVISION,
                camera_role="station",
                camera_moves_with=["yaw"],
                pickup_yaw_deg=ref["yaw"],
                target=ref["center"],
                camera=dict(
                    camera_matrix=WORKING.dot(k).tolist(),
                    distortion=dist.tolist(),
                    body_mm_from_working_pixel=report["mapping"],
                ),
                body_mapping_validated=True,
                sensor_size=[1920, 1080],
                calibration_report=dict(held=report, binding=p["device_binding"]),
            )
            name = "held_station_calibration.json"
        else:
            raise ValueError("未知导出类型")
        path = self.path.with_name(name)
        temp = path.with_suffix(".tmp")
        temp.write_text(
            json.dumps(config, ensure_ascii=False, indent=2, allow_nan=False),
            encoding="utf8",
        )
        if kind == "held":
            load_held_station(config["pickup_yaw_deg"], temp)
        temp.replace(path)
        return dict(file=name, sha256=digest(config))
