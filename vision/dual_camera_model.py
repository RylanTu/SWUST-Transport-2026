from camera_bindings import CAMERA_SIZES
"""分别保存两路相机的原像素标定、独立验收点和局部动作比例。

T 点参与拟合，V 点只用于检验；不能拿拟合误差代替独立点的实际精度。
"""

import copy
import json
import math
from pathlib import Path
import cv2
import numpy as np


def points(spacing):
    return [
        dict(
            id=("%s%02d" % ("T" if col % 2 == 0 else "V", row * 5 + col + 1)),
            x=(col - 2) * spacing,
            y=(1 - row) * spacing,
            train=col % 2 == 0,
        )
        for row in range(3)
        for col in range(5)
    ]


def new_profile(role):
    return dict(
        square_mm=20 if role == "station" else 10,
        spacing_mm=40 if role == "station" else 20,
        size=list(CAMERA_SIZES[role]),
        samples=[],
        lens=None,
        points={},
        plane=None,
        reference=None,
        gains={},
        base=None,
        validations=[],
    )


class CalibrationModel:
    def __init__(self, path):
        self.path = Path(path)
        self.data = (
            json.loads(self.path.read_text(encoding="utf8"))
            if self.path.exists()
            else dict(
                version=1,
                profiles={role: new_profile(role) for role in ("station", "gripper")},
            )
        )
        if self.data.get("version") != 1:
            raise ValueError("标定文件版本不支持")
        # 空草稿可直接采用实际尺寸；已有镜头/平面数据保留，等待显式清除重标。
        for role, profile in self.data["profiles"].items():
            if not any(profile.get(k) for k in ("samples", "lens", "points", "plane")):
                profile["size"] = list(CAMERA_SIZES[role])

    def save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp = self.path.with_suffix(".tmp")
        temp.write_text(
            json.dumps(self.data, ensure_ascii=False, indent=2, allow_nan=False),
            encoding="utf8",
        )
        temp.replace(self.path)
        exported = self.path.with_name("dual_camera_parameters.json")
        if exported.exists():
            exported.unlink()

    def profile(self, role):
        if role not in ("station", "gripper"):
            raise ValueError("相机无效")
        return self.data["profiles"][role]

    def snapshot(self):
        d = copy.deepcopy(self.data)
        for role, p in d["profiles"].items():
            p["sample_count"] = len(p.pop("samples"))
            p["paper_points"] = points(p["spacing_mm"])
        return d

    def reset(self, role, kind):
        p = self.profile(role)
        if kind == "lens":
            p["size"] = list(CAMERA_SIZES[role])
            p["samples"] = []
            p["lens"] = None
            p.pop("device_binding", None)
        elif kind != "plane":
            raise ValueError("清除对象无效")
        p.update(
            points={}, plane=None, reference=None, gains={}, base=None, validations=[]
        )
        self.save()

    def paper(self, role, square, spacing):
        if square not in (10, 20) or spacing not in (20, 40):
            raise ValueError("使用配套10/20 mm棋盘及20/40 mm点阵")
        p = self.profile(role)
        if p["samples"] and square != p["square_mm"]:
            raise ValueError("先清除镜头样本，再更改方格尺寸")
        if p["points"] and spacing != p["spacing_mm"]:
            raise ValueError("先清除点阵数据，再更改点距")
        p.update(square_mm=square, spacing_mm=spacing)
        self.save()

    def add_chess(self, role, frame):
        p = self.profile(role)
        if list(frame.shape[1::-1]) != p["size"]:
            raise ValueError("原图尺寸必须与当前相机标定尺寸一致")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if hasattr(cv2, "findChessboardCornersSB"):
            found, corners = cv2.findChessboardCornersSB(gray, (9, 6))
        else:
            found, corners = cv2.findChessboardCorners(gray, (9, 6))
            if found:
                corners = cv2.cornerSubPix(
                    gray,
                    corners,
                    (7, 7),
                    (-1, -1),
                    (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001),
                )
        if not found:
            raise ValueError("未找到完整9×6内角点；检查尺寸、清晰度和留白")
        sample = corners.reshape(-1, 2)
        if any(
            np.mean(np.linalg.norm(sample - np.asarray(old), axis=1)) < 8
            for old in p["samples"]
        ):
            raise ValueError("与已有样本过近；请改变纸板位置、距离或倾角")
        p["samples"].append(sample.tolist())
        self.save()
        return dict(count=len(p["samples"]))

    def fit_lens(self, role):
        p = self.profile(role)
        if len(p["samples"]) < 15:
            raise ValueError("至少15个不同姿态，建议20～25个")
        obj = np.zeros((54, 3), np.float32)
        obj[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) * p["square_mm"]
        img = [np.asarray(v, np.float32).reshape(-1, 1, 2) for v in p["samples"]]
        rms, k, dist, rs, ts = cv2.calibrateCamera(
            [obj] * len(img), img, tuple(p["size"]), None, None
        )
        errors = []
        for measured, r, t in zip(img, rs, ts):
            projected, _ = cv2.projectPoints(obj, r, t, k, dist)
            errors.append(
                float(np.sqrt(np.mean(np.sum((projected - measured) ** 2, axis=2))))
            )
        if not np.isfinite(k).all() or not np.isfinite(dist).all() or rms > 1:
            raise ValueError("镜头RMS %.3f px未通过1px上限，请补拍或重采" % rms)
        p.update(
            lens=dict(
                matrix=k.tolist(),
                distortion=dist.tolist(),
                rms=float(rms),
                per_view_px=errors,
            ),
            points={},
            plane=None,
            reference=None,
            gains={},
            base=None,
            validations=[],
        )
        self.save()
        return p["lens"]

    def correct(self, role, frame):
        p = self.profile(role)
        if not p["lens"]:
            return frame.copy(), "raw_native"
        lens = p["lens"]
        return (
            cv2.undistort(
                frame, np.asarray(lens["matrix"]), np.asarray(lens["distortion"])
            ),
            "undistorted_native",
        )

    def record_point(self, role, frame, point_id, u, v):
        p = self.profile(role)
        if not p["lens"]:
            raise ValueError("先完成该相机镜头拟合；点阵使用去畸变坐标")
        wanted = next((q for q in points(p["spacing_mm"]) if q["id"] == point_id), None)
        if wanted is None:
            raise ValueError("点号无效")
        if not (0 <= u < frame.shape[1] and 0 <= v < frame.shape[0]):
            raise ValueError("点击超出画面")
        x, y = int(u), int(v)
        left, top = max(0, x - 22), max(0, y - 22)
        crop = frame[
            top : min(y + 23, frame.shape[0]), left : min(x + 23, frame.shape[1])
        ]
        gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
        _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        candidates = []
        for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
            m = cv2.moments(c)
            area = m["m00"]
            perimeter = cv2.arcLength(c, True)
            if not (
                5 < area < 1300
                and perimeter > 0
                and 4 * math.pi * area / perimeter**2 > 0.55
            ):
                continue
            a, b = left + m["m10"] / area, top + m["m01"] / area
            if math.hypot(a - u, b - v) < 12:
                candidates.append((math.hypot(a - u, b - v), a, b))
        if not candidates:
            raise ValueError("点击附近未找到黑点中心；请放大冻结图后重选")
        _, u, v = min(candidates)
        p["points"][point_id] = dict(wanted, u=float(u), v=float(v))
        p["plane"] = None
        p["validations"] = []
        self.save()
        return p["points"][point_id]

    def fit_plane(self, role):
        p = self.profile(role)
        train = [q for q in points(p["spacing_mm"]) if q["train"]]
        if any(q["id"] not in p["points"] for q in train):
            raise ValueError("请先录齐9个T点")
        rows = [p["points"][q["id"]] for q in train]
        uv = np.asarray([[r["u"], r["v"]] for r in rows], np.float64)
        xy = np.asarray([[r["x"], r["y"]] for r in rows], np.float64)
        if cv2.contourArea(cv2.convexHull(uv.astype(np.float32))) < 100:
            raise ValueError("点分布退化，检查点号与点击位置")
        h, _ = cv2.findHomography(uv, xy, 0)
        if h is None or not np.isfinite(h).all() or abs(np.linalg.det(h)) < 1e-12:
            raise ValueError("平面拟合退化")
        train_error = np.linalg.norm(
            cv2.perspectiveTransform(uv[None], h)[0] - xy, axis=1
        )
        vals = [
            p["points"][q["id"]]
            for q in points(p["spacing_mm"])
            if not q["train"] and q["id"] in p["points"]
        ]
        errors = []
        for r in vals:
            actual = cv2.perspectiveTransform(
                np.array([[[r["u"], r["v"]]]], np.float64), h
            )[0, 0]
            errors.append(
                dict(
                    id=r["id"],
                    error_mm=float(np.linalg.norm(actual - [r["x"], r["y"]])),
                )
            )
        passed = (
            len(errors) == 6
            and max(r["error_mm"] for r in errors) <= 2
            and np.mean([r["error_mm"] for r in errors]) <= 1
        )
        p["plane"] = dict(
            homography=h.tolist(),
            train_max_mm=float(train_error.max()),
            validation=errors,
            validated=bool(passed),
            space="undistorted_native",
            uv_hull=cv2.convexHull(uv.astype(np.float32)).reshape(-1, 2).tolist(),
        )
        self.save()
        return p["plane"]

    def observation(self, role, feature, pose, height, region):
        p = self.profile(role)
        if not all(math.isfinite(float(feature[k])) for k in ("u", "v")):
            raise ValueError("目标坐标无效")
        if not math.isfinite(float(height)) or not 0 <= float(height) <= 135:
            raise ValueError("观察升降值须为0～135 mm")
        if region not in ("near", "middle", "far", "left", "right"):
            raise ValueError("区域无效")
        return dict(
            feature=feature,
            pose=pose,
            height_mm=float(height),
            region=region,
            space="undistorted_native" if p["lens"] else "raw_native",
        )

    def reference(self, role, obs):
        p = self.profile(role)
        p["reference"] = copy.deepcopy(obs)
        p["gains"] = {}
        p["base"] = None
        p["validations"] = []
        self.save()

    def gain(self, role, after, axis, actual):
        p = self.profile(role)
        before = p["base"]
        allowed = ("forward", "lateral") if role == "station" else ("push", "yaw")
        if axis not in allowed or not before:
            raise ValueError("先采集动作前基准，再选择正确轴")
        if p["reference"] and p["reference"]["height_mm"] != after["height_mm"]:
            raise ValueError("观察高度已改变，请先在此高度重新记录目标基准")
        if not math.isfinite(float(actual)) or abs(actual) < 0.1:
            raise ValueError("填写实际运动量，不能为0")
        if (
            before.get("target_height_mm") != after.get("target_height_mm")
            or before["height_mm"] != after["height_mm"]
            or before["region"] != after["region"]
            or before["space"] != after["space"]
        ):
            raise ValueError("前后样本高度、区域与坐标空间必须一致")
        if role == "gripper":
            other = "yaw_deg" if axis == "push" else "push_mm"
            if (
                other in before["pose"]
                and other in after["pose"]
                and abs(before["pose"][other] - after["pose"][other]) > 0.3
            ):
                raise ValueError("两次观测之间改变了其他轴，不能用于单轴比例标定")
        keys = ("u", "v")
        delta = np.asarray(
            [after["feature"][k] - before["feature"][k] for k in keys], float
        )
        if np.linalg.norm(delta) < 0.2:
            raise ValueError("图像变化太小，无法可靠测量比例")
        key = after["region"]
        group = p["gains"].setdefault(key, {})
        group[axis] = dict(
            column=(delta / float(actual)).tolist(),
            actual=float(actual),
            before=before,
            after=after,
        )
        axes = ("forward", "lateral") if role == "station" else ("push", "yaw")
        matrix = (
            np.column_stack([group[a]["column"] for a in axes])
            if all(a in group for a in axes)
            else None
        )
        status = dict(complete=matrix is not None)
        if matrix is not None:
            condition = float(np.linalg.cond(matrix))
            status.update(
                matrix=matrix.tolist(),
                condition=condition if math.isfinite(condition) else None,
            )
            status["usable"] = bool(math.isfinite(condition) and condition < 500)
        p["base"] = None
        p["validations"] = []
        self.save()
        return status


def grip_feature(frame, color, anchor=None):
    from recognition import color_mask

    mask = color_mask(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), str(color), "material")
    rows = []
    for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]:
        if len(c) < 20 or cv2.contourArea(c) < 100:
            continue
        (u, v), (w, h), a = cv2.fitEllipse(c)
        if min(w, h) < 10 or min(w, h) / max(w, h) < 0.6 or max(w, h) > 700:
            continue
        if not (
            w / 2 < u < frame.shape[1] - w / 2 and h / 2 < v < frame.shape[0] - h / 2
        ):
            continue
        circularity = (
            4 * math.pi * cv2.contourArea(c) / max(cv2.arcLength(c, True) ** 2, 1)
        )
        if circularity < 0.6:
            continue
        rows.append(dict(u=float(u), v=float(v), r=math.sqrt(w * h) / 2))
    if not rows:
        return None
    anchor = anchor or (frame.shape[1] / 2, frame.shape[0] / 2)
    nearest = min(
        rows, key=lambda p: math.hypot(p["u"] - anchor[0], p["v"] - anchor[1])
    )
    return (
        nearest
        if math.hypot(nearest["u"] - anchor[0], nearest["v"] - anchor[1]) <= 80
        else None
    )
