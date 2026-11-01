"""上位机与识别端共用的标定验收规则；本模块不读写电机接口。"""

import hashlib
import json
import math
from pathlib import Path
import cv2
import numpy as np

REVISION = "guide-forward-25-v1"


def check_context(profile, observation, role):
    """核对高度、去畸变空间和姿态覆盖范围，返回本区域实测雅可比矩阵。

    底盘两列对应前后/横向毫米；夹爪两列对应前推毫米/旋转角度。
    不能把相机像素方向直接当作车身方向，也不能跨高度复用比例。
    """
    reference = profile.get("reference")
    if not reference or observation.get("space") != "undistorted_native":
        raise ValueError("需要去畸变坐标和有效目标基准")
    for key in ("height_mm", "target_height_mm"):
        if (
            key not in reference
            or key not in observation
            or not all(math.isfinite(v) for v in (reference[key], observation[key]))
            or abs(reference[key] - observation[key]) > 0.1
        ):
            raise ValueError("观察高度或目标平面高度已变化，请重新标定")
    if (
        abs(profile.get("plane_height_mm", -999) - observation["target_height_mm"])
        > 0.1
    ):
        raise ValueError("目标平面与点阵标定高度不一致")
    group = profile["gains"].get(observation["region"], {})
    axes = ("forward", "lateral") if role == "station" else ("push", "yaw")
    if not all(a in group for a in axes):
        raise ValueError("当前区域比例不完整")
    if role == "gripper":
        poses = [
            v.get(side, {}).get("pose", {})
            for v in group.values()
            for side in ("before", "after")
        ]
        for key in ("push_mm", "yaw_deg"):
            values = [p[key] for p in poses if key in p]
            current = observation.get("pose", {}).get(key)
            if len(values) != 4 or current is None or not math.isfinite(current):
                raise ValueError("缺少标定或当前机构姿态")
            if not min(values) - 0.3 <= current <= max(values) + 0.3:
                raise ValueError("机构姿态超出本区域实测范围，请补测该姿态")
    matrix = np.column_stack([group[a]["column"] for a in axes])
    if not np.isfinite(matrix).all() or np.linalg.cond(matrix) >= 500:
        raise ValueError("比例矩阵退化")
    return matrix


def physical_verified(profile, role):
    """逐点检查两次实物验收，缺测、重复记录或超过 2 mm 均不通过。"""
    required = 5 if role == "station" else 9
    rows = [r for r in profile["validations"] if r["kind"] == "static"]
    for point in range(1, required + 1):
        for repeat in (1, 2):
            matches = [
                r
                for r in rows
                if r.get("point_id") == point and r.get("repeat") == repeat
            ]
            if len(matches) != 1:
                return False
            r = matches[0]
            if (
                not r["success"]
                or not math.isfinite(r["error_mm"])
                or not 0 <= r["error_mm"] <= 2
            ):
                return False
            try:
                check_context(profile, r["observation"], role)
            except (ValueError, KeyError, TypeError):
                return False
    return True


class RuntimeCalibration:
    def __init__(self, path, role):
        raw = Path(path).read_bytes()
        self.digest = hashlib.sha256(raw).hexdigest()
        data = json.loads(raw)
        if data.get("mount_revision") != REVISION:
            raise ValueError("安装版本不匹配，禁止沿用旧标定")
        self.profile = data["profiles"][role]
        self.role = role
        p = self.profile
        if not (
            p.get("ready_for_integration")
            and p.get("lens")
            and p.get("plane", {}).get("validated")
            and physical_verified(p, role)
        ):
            raise ValueError("标定尚未完成全部点位验收")

    def correct(self, frame):
        if list(frame.shape[1::-1]) != self.profile["size"]:
            raise ValueError("图像分辨率与标定不符")
        lens = self.profile["lens"]
        return cv2.undistort(
            frame, np.array(lens["matrix"]), np.array(lens["distortion"])
        )

    def correction(self, observation):
        # 图像误差为“当前减基准”，因此解 J·step = -error。
        # 限幅整体缩放各轴，保持解的方向；这里只计算建议量，不发送动作。
        matrix = check_context(self.profile, observation, self.role)
        error = np.array(
            [
                observation["feature"][k] - self.profile["reference"]["feature"][k]
                for k in ("u", "v")
            ]
        )
        if not np.isfinite(error).all():
            raise ValueError("Invalid target coordinates")
        step = np.linalg.solve(matrix, -error)
        limit = 40 if self.role == "station" else 5
        step *= min(1.0, limit / max(abs(step).max(), 1e-9))
        return dict(
            zip(
                ("forward", "lateral") if self.role == "station" else ("push", "yaw"),
                map(float, step),
            )
        )
