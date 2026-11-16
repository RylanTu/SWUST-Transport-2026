from camera_bindings import CAMERA_SIZES, CAMERA_FPS, QR_CAMERA
"""离线与实时识别模块，导入时不打开串口或摄像头。"""

import argparse
import json
import os
import re
import time
from pathlib import Path

import cv2
import numpy as np

KINDS = {
    "K": "qr",
    "B": "barcode",
    "G": "shape",
    "D": "digits",
    "T": "text",
    "C": "color",
    "O": "object3d",
}
COLORS = {
    "1": [((0, 80, 50), (10, 255, 255)), ((170, 80, 50), (180, 255, 255))],
    "2": [((15, 70, 70), (35, 255, 255))],
    "3": [((109, 80, 45), (135, 255, 255))],
    "4": [((36, 55, 40), (85, 255, 255))],
    "5": [((0, 0, 0), (180, 255, 65))],
    "6": [((86, 35, 105), (108, 255, 255))],
}


class RecognitionError(RuntimeError):
    pass


class ColorCalibration:
    """停车事务式HSV标定，各颜色识别器共用。"""

    def __init__(self, path=None):
        self.path = Path(
            path
            or os.getenv(
                "SWUST_COLOR_CONFIG",
                str(Path(__file__).resolve().parent / "color_calibration.json"),
            )
        )
        self.saved = self.defaults()
        self.load_error = None
        if self.path.exists():
            try:
                data = json.loads(self.path.read_text(encoding="utf-8"))
                self.validate(data)
                # 只升级未修改过的旧默认红色阈值，保留自定义范围。
                legacy_red = json.loads(json.dumps(COLORS["1"]))
                if data["groups"]["material"]["ranges"]["1"] == legacy_red:
                    data["groups"]["material"]["ranges"]["1"] = self.defaults()[
                        "groups"
                    ]["material"]["ranges"]["1"]
                self.saved = data
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.load_error = str(exc)
                print("Color config error; using defaults:", exc)
        self.draft = None
        self.samples = {}
        self.verified = set()
        self.dirty = False
        self.margins = [3, 15, 20]

    @staticmethod
    def defaults():
        data = json.loads(
            json.dumps(
                {
                    "version": 1,
                    "groups": {
                        group: {"ranges": COLORS, "controls": {}}
                        for group in ("material", "ring")
                    },
                }
            )
        )
        # 当前相机和照明下，红色反光顶面可能偏品红。
        data["groups"]["material"]["ranges"]["1"][1][0] = [140, 25, 25]
        return data

    @staticmethod
    def validate(data):
        if (
            not isinstance(data, dict)
            or data.get("version") != 1
            or not isinstance(data.get("groups"), dict)
            or set(data["groups"]) != {"material", "ring"}
        ):
            raise ValueError("CONFIG VERSION")
        for group in data["groups"].values():
            if (
                not isinstance(group, dict)
                or not isinstance(group.get("ranges"), dict)
                or set(group["ranges"]) != set("123456")
            ):
                raise ValueError("CONFIG COLORS")
            for bands in group["ranges"].values():
                if not isinstance(bands, list) or not 1 <= len(bands) <= 2:
                    raise ValueError("CONFIG BANDS")
                for low, high in bands:
                    if len(low) != 3 or len(high) != 3:
                        raise ValueError("CONFIG HSV")
                    for a, b, limit in zip(low, high, (180, 255, 255)):
                        if (
                            type(a) is not int
                            or type(b) is not int
                            or not 0 <= a <= b <= limit
                        ):
                            raise ValueError("CONFIG LIMIT")
            controls = group.get("controls", {})
            if not isinstance(controls, dict) or set(controls) - {
                "exposure",
                "white_balance",
            }:
                raise ValueError("CONFIG CONTROLS")
            for value in controls.values():
                if not isinstance(value, (int, float)) or not np.isfinite(value):
                    raise ValueError("CONFIG CONTROLS")

    @property
    def active(self):
        return self.draft is not None

    def begin(self):
        if self.active:
            raise RecognitionError("CAL BUSY")
        self.draft = json.loads(json.dumps(self.saved))
        self.samples = {}
        self.verified = set()
        self.dirty = False
        self.margins = [3, 15, 20]

    def cancel(self):
        self.draft = None
        self.samples = {}
        self.verified = set()
        self.dirty = False

    def ranges(self, group="material", draft=False):
        config = self.draft if draft and self.active else self.saved
        return config["groups"][group]["ranges"]

    def reset(self, group):
        self.require_active()
        self.draft["groups"][group] = self.defaults()["groups"][group]
        self.samples = {k: v for k, v in self.samples.items() if k[0] != group}
        self.verified = {k for k in self.verified if k[0] != group}
        self.dirty = True

    def require_active(self):
        if not self.active:
            raise RecognitionError("CAL NOT ACTIVE")

    def sample(self, group, code, hsv_points):
        self.require_active()
        points = np.asarray(hsv_points, dtype=np.float32).reshape(-1, 3)
        if len(points) < 100 or not np.isfinite(points).all():
            raise RecognitionError("CAL QUALITY")
        if code == "5":
            # 黑色反光顶面是中性灰；拒绝有色或亮地面。
            valid = (points[:, 2] <= 65) | (
                (points[:, 1] <= 80) & (points[:, 2] <= 110)
            )
        else:
            valid = (points[:, 1] >= 35) & (points[:, 2] >= 35) & (points[:, 2] <= 250)
        coverage = float(np.mean(valid))
        if coverage < 0.65:
            raise RecognitionError("CAL QUALITY")
        colored = points[valid]
        lo = np.percentile(colored, 5, axis=0)
        hi = np.percentile(colored, 95, axis=0)
        if code == "5":
            if np.median(colored[:, 2]) > 100:
                raise RecognitionError("CAL QUALITY")
            ceiling = min(120, int(hi[2]) + self.margins[2])
            bands = [[[0, 0, 0], [180, 255, min(65, ceiling)]]]
            if ceiling > 65:
                bands.append([[0, 0, 66], [180, 80, ceiling]])
            spread = hi[2] - lo[2]
        else:
            # 色相循环，179与0相邻，红色范围可跨零。
            hist = np.bincount(colored[:, 0].astype(int), minlength=180)
            center = int(np.argmax(hist))
            hue = (colored[:, 0] - center + 90) % 180 - 90
            hlow, hhigh = np.percentile(hue, (5, 95))
            if hhigh - hlow > 24 or hi[1] - lo[1] > 140 or hi[2] - lo[2] > 150:
                raise RecognitionError("CAL QUALITY")
            start, end = (
                int(np.floor(center + hlow)) - self.margins[0],
                int(np.ceil(center + hhigh)) + self.margins[0],
            )
            slow, vlow = max(35, int(lo[1]) - self.margins[1]), max(
                25, int(lo[2]) - self.margins[2]
            )
            shigh, vhigh = min(255, int(hi[1]) + self.margins[1]), min(
                255, int(hi[2]) + self.margins[2]
            )
            if start < 0:
                intervals = [(0, end), (start + 180, 179)]
            elif end >= 180:
                intervals = [(start, 179), (0, end - 180)]
            else:
                intervals = [(start, end)]
            bands = [[[a, slow, vlow], [b, shigh, vhigh]] for a, b in intervals]
            spread = (hhigh - hlow) * 2
        quality = int(round(100 * coverage * max(0.5, 1 - float(spread) / 150)))
        self.draft["groups"][group]["ranges"][code] = bands
        self.samples[(group, code)] = points.copy()
        self.verified.discard((group, code))
        self.dirty = True
        return quality, int(round(100 * coverage))

    def tune(self, group, code, axis):
        self.require_active()
        if (group, code) not in self.samples:
            raise RecognitionError("CAL NO SAMPLE")
        choices = ((3, 6, 10), (15, 30, 45), (20, 40, 60))[axis]
        self.margins[axis] = choices[(choices.index(self.margins[axis]) + 1) % 3]
        return self.sample(group, code, self.samples[(group, code)])

    def preview(self, group, code, hsv_points):
        self.require_active()
        if (group, code) not in self.samples:
            raise RecognitionError("CAL NO SAMPLE")
        scores = color_point_scores(hsv_points, self.ranges(group, draft=True))
        ranked = sorted(scores, key=scores.get, reverse=True)
        best, second = ranked[:2]
        coverage = int(round(100 * scores[best]))
        quality = int(round(100 * max(0, scores[best] - scores[second])))
        if best != code or scores[best] < 0.65 or scores[best] - scores[second] < 0.15:
            self.verified.discard((group, code))
            raise RecognitionError("CAL CONFLICT")
        self.verified.add((group, code))
        return quality, coverage, best

    def save(self):
        self.require_active()
        if not self.dirty:
            raise RecognitionError("CAL NO SAMPLE")
        if set(self.samples) - self.verified:
            raise RecognitionError("CAL VERIFY")
        # 提交前用后续编辑后的阈值重新检查先前样本。
        for (group, code), points in self.samples.items():
            self.preview(group, code, points)
        self.validate(self.draft)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        import tempfile

        temporary = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                dir=str(self.path.parent),
                prefix=self.path.name + ".",
                suffix=".tmp",
                delete=False,
            ) as stream:
                temporary = stream.name
                json.dump(self.draft, stream, ensure_ascii=False, indent=2)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, str(self.path))
        finally:
            if temporary is not None and os.path.exists(temporary):
                os.unlink(temporary)
        self.saved = self.draft
        self.load_error = None
        self.cancel()


def color_point_scores(hsv_points, ranges):
    points = np.asarray(hsv_points).reshape(-1, 3)
    if not len(points):
        raise RecognitionError("CAL QUALITY")
    scores = {}
    for code, bands in ranges.items():
        selected = np.zeros(len(points), dtype=bool)
        for low, high in bands:
            selected |= np.all(
                (points >= np.array(low)) & (points <= np.array(high)), axis=1
            )
        scores[code] = float(np.mean(selected))
    return scores


COLOR_CALIBRATION = ColorCalibration()


def color_mask(hsv, code, group="material", draft=False):
    if group == "material" and not draft:
        from material_circle_fast import material_color_mask

        return material_color_mask(
            hsv, code, COLOR_CALIBRATION.ranges(group).get(code, [])
        )
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in COLOR_CALIBRATION.ranges(group, draft).get(code, []):
        mask |= cv2.inRange(
            hsv, np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8)
        )
    return mask


def apply_camera_controls(capture, group="material", draft=False, device=None):
    if group is None:
        return
    config = (
        COLOR_CALIBRATION.draft
        if draft and COLOR_CALIBRATION.active
        else COLOR_CALIBRATION.saved
    )
    controls = config["groups"][group].get("controls", {})
    if device is not None:
        from qr_capture import configure_positioning_controls
        phased = os.getenv('SWUST_GRIPPER_PHASE_EXPOSURE') == '1'
        exposure_us = int(os.getenv('SWUST_GRIPPER_EXPOSURE_US','0')) if group == 'material' and not phased else 0
        if exposure_us:
            try:
                actual = configure_positioning_controls(device,controls.get('white_balance'),exposure_us)
                print('GRIPPER_EXPOSURE device=%s exposure_us=%s' % (device,actual),flush=True)
                return
            except (OSError,ValueError) as exc:
                print('GRIPPER_EXPOSURE manual failed; auto fallback: %s' % exc,flush=True)
        configure_positioning_controls(device, controls.get("white_balance"))
        return
    if not capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75):
        raise RecognitionError("AUTO EXPOSURE CONTROL ERROR")
    if "white_balance" in controls:
        if not capture.set(cv2.CAP_PROP_AUTO_WB, 0) or not capture.set(
            cv2.CAP_PROP_WB_TEMPERATURE, controls["white_balance"]
        ):
            raise RecognitionError("CONTROL ERROR")


def material_top_circles(
    frame,
    expected_radius=36,
    allow_black=False,
    hough_param2=25,
    target_color=None,
    fast_search=False,
    candidate_mode='hough',
):
    """要求顶面颜色均匀且居中，排除暗侧壁及阴影底部。"""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    from material_circle_fast import material_edge_candidates

    if candidate_mode=='contour':
        from material_circle_fast import contour_edge_candidates
        gray,circles,edge_channels=contour_edge_candidates(frame,expected_radius)
    else:
        gray, circles, edge_channels = material_edge_candidates(
            frame, hsv, hough_param2, expected_radius if fast_search else None,
            grayscale_only=candidate_mode=='gray'
        )
    if circles is None:
        circles = np.empty((1, 0, 4), np.float32)
    angles = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    masks = {
        str(code): color_mask(hsv, code, "material")
        for code in COLOR_CALIBRATION.ranges("material")
    }
    rows = []
    black_validation_cache = {}
    for u, v, r, source in circles[0]:
        edge_distance = edge_channels[int(source)]
        # 验证整个周边，不只检查侧壁短弧。
        xs = np.round(float(u) + float(r) * np.cos(angles)).astype(int)
        ys = np.round(float(v) + float(r) * np.sin(angles)).astype(int)
        inside = (xs >= 0) & (xs < gray.shape[1]) & (ys >= 0) & (ys < gray.shape[0])
        if np.mean(inside) < 0.9:
            continue
        support = float(np.mean(edge_distance[ys[inside], xs[inside]] < 2.5))
        quality = support - (
            2 * abs(float(r) - expected_radius) / expected_radius
            if expected_radius
            else 0
        )
        if quality < 0.35:
            continue
        margin = int(np.ceil(float(r) * 1.2)) + 2
        x0, y0 = max(0, round(float(u)) - margin), max(0, round(float(v)) - margin)
        x1, y1 = min(gray.shape[1], round(float(u)) + margin + 1), min(
            gray.shape[0], round(float(v)) + margin + 1
        )
        local_masks = {code: mask[y0:y1, x0:x1] for code, mask in masks.items()}
        local_hsv = hsv[y0:y1, x0:x1]
        face = np.zeros((y1 - y0, x1 - x0), np.uint8)
        local_center = (round(float(u)) - x0, round(float(v)) - y0)
        cv2.circle(face, local_center, round(float(r) * 0.85), 255, -1)
        area = max(1, cv2.countNonZero(face))
        scores = {
            code: cv2.countNonZero(cv2.bitwise_and(mask, face)) / float(area)
            for code, mask in local_masks.items()
        }
        from material_circle_fast import black_top_is_valid, black_weak_top_is_valid

        black_valid = allow_black and black_top_is_valid(
            hsv, float(u), float(v), float(r), support, cache=black_validation_cache
        )
        if (
            allow_black
            and not black_valid
            and expected_radius
            and abs(float(r) - expected_radius) <= expected_radius * 0.2
        ):
            black_valid = black_weak_top_is_valid(
                hsv, float(u), float(v), float(r), support, circles[0], edge_channels
            )
        if black_valid:
            scores["5"] = max(scores.get("5", 0), 0.9)
            # 暗且低饱和黑面可能落入红蓝色相范围；强几何验证后，仅高饱和像素作为竞争颜色证据。

            neutral_dark = (local_hsv[:, :, 1] <= 80) & (local_hsv[:, :, 2] <= 65)
            if np.mean(neutral_dark[face > 0]) >= 0.85:
                for item in scores:
                    if item != "5":
                        competing = local_masks[item].copy()
                        competing[neutral_dark] = 0
                        scores[item] = cv2.countNonZero(
                            cv2.bitwise_and(competing, face)
                        ) / float(area)
        ranked = sorted(
            (code for code in scores if allow_black or code != "5"),
            key=scores.get,
            reverse=True,
        )
        code = ranked[0]
        coverage = scores[code]
        # 亮度通道只补充灰度边缘弱或反光的颜色。
        # 红色在亮度通道要求更强整圆及顶面证据，黄色和浅蓝规则不变。
        if source == 1 and code not in ("3", "4", "5"):
            if code != "1" or support < 0.9 or coverage < 0.85:
                continue
        # 黑圆也可能是夹爪或车轮，需标定后明确允许。
        if code == "5" and not black_valid:
            continue
        # 反光阴影可能使大量顶面超出饱和度或亮度阈值；仍需足够颜色证据及明显主颜色。

        evidence = sum(scores[item] for item in ranked)
        if (
            coverage < 0.35
            or coverage / max(evidence, 1e-6) < 0.8
            or coverage - scores[ranked[1]] < 0.2
        ):
            continue
        moments = cv2.moments(
            face if code == "5" else cv2.bitwise_and(local_masks[code], face)
        )
        cu, cv = (
            x0 + moments["m10"] / moments["m00"],
            y0 + moments["m01"] / moments["m00"],
        )
        if (cu - u) ** 2 + (cv - v) ** 2 > (float(r) * 0.5) ** 2:
            continue
        # 仅当周围区域也主要为红色时比较内外亮度，避免白色标定板比暗红顶面更亮导致误拒绝。

        if code == "1":
            ring = np.zeros(face.shape, np.uint8)
            cv2.circle(ring, local_center, round(float(r) * 1.16), 255, -1)
            cv2.circle(ring, local_center, round(float(r) * 1.02), 0, -1)
            red_ring = cv2.bitwise_and(local_masks[code], ring)
            face_brightness = np.median(local_hsv[:, :, 2][face > 0])
            # 较暗的圆柱底部也可能形成完整强圆边缘。
            if face_brightness < 68:
                continue
            if (
                cv2.countNonZero(red_ring) >= cv2.countNonZero(ring) * 0.5
                and face_brightness
                <= np.percentile(local_hsv[:, :, 2][red_ring > 0], 25) + 5
            ):
                continue
        # 顶面外缘通常有沿圆周一致的亮度落差；反光纹理的小圆只有局部落差。
        # 仅作为候选排序的辅助证据，不要求暗物块比白色地面亮。
        rim_values = []
        for factor in (0.85, 1.12):
            rx = np.clip(np.rint(u + factor*r*np.cos(angles)).astype(int), 0, gray.shape[1]-1)
            ry = np.clip(np.rint(v + factor*r*np.sin(angles)).astype(int), 0, gray.shape[0]-1)
            rim_values.append(hsv[ry, rx, 2].astype(float))
        rim_contrast = max(0., float(np.mean(rim_values[0]-rim_values[1] > 8)) - .5)
        # 细尺度只用于找回反光红顶面；必须同时有完整圆缘和连续外侧落差，
        # 不让新增的纹理候选进入普通颜色/底环筛选。
        if source == 2 and (code != "1" or support < .9 or coverage < .7 or rim_contrast < .2):
            continue
        rows.append(
            dict(
                u=float(u),
                v=float(v),
                r=float(r),
                color=code,
                coverage=coverage,
                support=support,
                quality=quality,
                rim_contrast=rim_contrast,
                black_geometry=bool(black_valid),
            )
        )
    coloured = [row for row in rows if row["color"] != "5"]
    rows = [
        row
        for row in rows
        if row["color"] != "5"
        or not any(
            (row["u"] - other["u"]) ** 2 + (row["v"] - other["v"]) ** 2
            < (row["r"] + other["r"]) ** 2
            for other in coloured
        )
    ]
    # 顶面与较大底环可能近乎同心；保留明显不同半径供几何筛选。

    selected = []
    # 重叠抑制也使用外缘证据，否则小反光圆会先把真实顶面候选删除，
    # 后面的几何筛选再准确也找不回已丢掉的圆。
    for row in sorted(rows, key=lambda row: row["quality"] + row["rim_contrast"], reverse=True):
        if any(
            row["color"] == other["color"]
            and min(row["r"], other["r"]) / max(row["r"], other["r"]) >= 0.82
            and (row["u"] - other["u"]) ** 2 + (row["v"] - other["v"]) ** 2
            < (min(row["r"], other["r"]) * 0.75) ** 2
            for other in selected
        ):
            continue
        selected.append(row)
    rows = selected
    if target_color is not None:
        allowed = (
            {str(c) for c in target_color}
            if isinstance(target_color, (tuple, list, set))
            else {str(target_color)}
        )
        rows = [row for row in rows if str(row["color"]) in allowed]
    if expected_radius:
        rows = [
            row
            for row in rows
            if abs(row["r"] - expected_radius) <= expected_radius * 0.2
        ]
    from material_circle_fast import refine_centers, occluded_top_circles

    rows = refine_centers(frame, rows)
    if (allow_black and (target_color is None or '5' in str(target_color))
            and not any(row['color']=='5' for row in rows)):
        from material_circle_fast import low_light_black_caps
        for candidate in low_light_black_caps(frame,hsv,expected_radius):
            if any(row['color']!='5' and np.hypot(row['u']-candidate['u'],row['v']-candidate['v']) < row['r']+candidate['r'] for row in rows):
                continue
            if not any(row['color']=='5' and np.hypot(row['u']-candidate['u'],row['v']-candidate['v']) < candidate['r']*.5 for row in rows):
                rows.append(candidate)
    if candidate_mode in ('contour', 'gray'):
        return rows  # 快速路径不再做Hough遮挡恢复，由调用方统一回退。
    rows.extend(
        occluded_top_circles(
            frame, hsv, masks, expected_radius, rows, allow_black, target_color
        )
    )
    if allow_black and not any(row["color"] == "5" for row in rows):
        allowed = (
            {str(c) for c in target_color}
            if isinstance(target_color, (tuple, list, set))
            else {str(target_color)}
        )
        if target_color is None or "5" in allowed:
            from material_circle_fast import recover_black_top
            # 快速搜索只覆盖顶面尺寸，不能拿它排除更大的包围侧壁。
            if fast_search:
                _, body_circles, body_edges = material_edge_candidates(frame, hsv, hough_param2)
            else:
                body_circles, body_edges = circles, edge_channels
            recovered = recover_black_top(
                frame, hsv, expected_radius,
                body_circles[0] if body_circles is not None else [], body_edges
            )
            # 已验证的有色顶面不能在恢复阶段再次成为黑色目标。

            rows.extend(
                row
                for row in recovered
                if not any(
                    other["color"] != "5"
                    and (row["u"] - other["u"]) ** 2 + (row["v"] - other["v"]) ** 2
                    < (row["r"] + other["r"]) ** 2
                    for other in rows
                )
            )
    return sorted(rows, key=lambda row: row["v"])


def working_frame(frame, size=(640, 480)):
    """先居中裁剪再等比例缩放，禁止将16:9拉伸为4:3；定位使用工作坐标，采集和扫码仍保留原高分辨率图。"""
    height, width = frame.shape[:2]
    out_w, out_h = size
    if (height, width) == (2464, 3264):
        # 使用IMX219整幅传感器，保留边缘并保持均匀几何比例。
        scale = min(out_w / width, out_h / height)
        rw, rh = round(width * scale), round(height * scale)
        resized = cv2.resize(frame, (rw, rh), interpolation=cv2.INTER_AREA)
        left, top = (out_w - rw) // 2, (out_h - rh) // 2
        return cv2.copyMakeBorder(
            resized, top, out_h - rh - top, left, out_w - rw - left, cv2.BORDER_CONSTANT
        )
    if width * out_h > height * out_w:
        crop_w = height * out_w // out_h
        left = (width - crop_w) // 2
        frame = frame[:, left : left + crop_w]
    elif width * out_h < height * out_w:
        crop_h = width * out_h // out_w
        top = (height - crop_h) // 2
        frame = frame[top : top + crop_h]
    return cv2.resize(frame, size, interpolation=cv2.INTER_AREA)


def open_camera(camera, backend=None, group="material", draft=False, size=(640, 480)):
    control_device = None
    if group is not None:
        camera = os.getenv("SWUST_COLOR_CAMERA_" + group.upper(), str(camera))
        camera = int(camera) if str(camera).isdigit() else camera
    # IMX219的V4L2输出是原始拜耳图，需要Argus图像处理转换为BGR。
    if isinstance(camera, str) and camera.startswith("csi:"):
        sensor = int(camera.split(":", 1)[1])
        # 物块与圆环共用全幅传感器；诊断仍可单独请求1080p。

        mode, width, height, fps = (
            (2, 1920, 1080, 30)
            if group is None and size == (1920, 1080)
            else (0, 3264, 2464, 21)
        )
        flip = int(os.getenv("SWUST_CSI_FLIP", "0"))
        if sensor < 0 or min(width, height) <= 0 or flip not in range(8):
            raise RecognitionError("CSI CONFIG ERROR")
        camera = (
            "nvarguscamerasrc sensor-id=%d sensor-mode=%d exposurecompensation=%g ! "
            "video/x-raw(memory:NVMM), width=(int)%d, height=(int)%d, "
            "format=(string)NV12, framerate=(fraction)%d/1 ! "
            "nvvidconv flip-method=%d ! "
            "video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! "
            "videoconvert ! video/x-raw, format=(string)BGR ! "
            "appsink max-buffers=1 drop=true sync=false"
        ) % (
            sensor,
            mode,
            float(os.getenv("SWUST_CSI_EXPOSURE_COMPENSATION", "-1.3")),
            width,
            height,
            fps,
            flip,
            width,
            height,
        )
        backend = cv2.CAP_GSTREAMER
    elif os.name == "posix" and (
        isinstance(camera, int)
        or isinstance(camera, str)
        and (camera.startswith("/dev/video") or camera.startswith("/dev/v4l/by-path/"))
    ):
        node = "/dev/video%d" % camera if isinstance(camera, int) else camera
        # 扫码兼容入口保留960p原图；缩放交给识别端，正式原图检查不可返回缩图。
        if group is None and node == os.getenv('SWUST_RECOGNITION_CAMERA', QR_CAMERA):
            camera = (
                'v4l2src device=%s ! image/jpeg,width=1280,height=960,framerate=30/1 ! '
                'jpegparse ! nvv4l2decoder mjpeg=1 ! nvvidconv ! '
                'video/x-raw,width=1280,height=960,format=BGRx ! videoconvert ! '
                'video/x-raw,format=BGR ! appsink max-buffers=1 drop=true sync=false'
            ) % json.dumps(node)
            capture = cv2.VideoCapture(camera, cv2.CAP_GSTREAMER)
            if not capture.isOpened():
                capture.release()
                raise RecognitionError('QR HARDWARE DECODE')
            return capture
        control_device = node
        width, height = CAMERA_SIZES["station" if group == "ring" else "gripper"]
        camera = (
            "v4l2src device=%s ! image/jpeg, width=(int)%d, height=(int)%d, framerate=(fraction)%d/1 ! "
            "jpegparse ! nvv4l2decoder mjpeg=1 ! nvvidconv ! video/x-raw,format=BGRx ! "
            "videoconvert ! video/x-raw, format=(string)BGR ! "
            "appsink max-buffers=1 drop=true sync=false"
        ) % (json.dumps(node), width, height, CAMERA_FPS["station" if group == "ring" else "gripper"])
        backend = cv2.CAP_GSTREAMER
    capture = (
        cv2.VideoCapture(camera)
        if backend is None
        else cv2.VideoCapture(camera, backend)
    )
    try:
        if os.name != "posix" and backend != cv2.CAP_GSTREAMER:
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        if control_device is not None:
            apply_camera_controls(capture, group, draft, device=control_device)
        else:
            apply_camera_controls(capture, group, draft)
        return capture
    except Exception:
        capture.release()
        raise


def task_valid(text):
    if not re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", text):
        return False
    a, b, c, d = text.split("+")
    return len(set(a)) == 3 and set(a) == set(c) and set(b) == set(d) == set("123")


def make_frame(kind, text):
    """与主控相同的19字节帧；超长内容拒绝，不截断。"""
    data = text.encode("utf-8")
    if len(data) > 15 or b"\0" in data:
        raise RecognitionError("RESULT TOO LONG")
    payload = data.ljust(15, b"\0")
    checksum = ord(kind)
    for value in payload:
        checksum ^= value
    return bytes([255, ord(kind)]) + payload + bytes([checksum, 254])


def crop_roi(frame, roi):
    if frame is None or frame.size == 0:
        raise RecognitionError("FRAME ERROR")
    if roi is None:
        return frame
    x, y, w, h = roi
    if (
        min(x, y) < 0
        or min(w, h) <= 0
        or x + w > frame.shape[1]
        or y + h > frame.shape[0]
    ):
        raise RecognitionError("ROI ERROR")
    return frame[y : y + h, x : x + w]


class StableResult:
    def __init__(self, count=3):
        self.required = count
        self.last = None
        self.count = 0

    def update(self, text):
        self.count = (
            self.count + 1 if text and text == self.last else (1 if text else 0)
        )
        self.last = text
        return text if self.count >= self.required else None


def result(kind, value, confidence=None):
    return {"kind": kind, "value": value, "confidence": confidence}


def barcode_views(gray):
    """保留条码细线，不腐蚀、平滑或强制二值化。"""
    views = [gray]
    scale = min(2.0, 2048.0 / max(gray.shape))
    if scale > 1:
        views.append(
            cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
        )
    views.append(cv2.rotate(views[-1], cv2.ROTATE_90_CLOCKWISE))
    return views


def read_codes(frame, kind, first_valid_task=False):
    values = set()
    if first_valid_task:
        # ZBar比在1080p运行全部OpenCV二维码路径更省时。
        try:
            from pyzbar.pyzbar import decode

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            for obj in decode(gray):
                if (obj.type == "QRCODE") == (kind == "qr"):
                    value = obj.data.decode("utf-8", errors="replace").strip()
                    if task_valid(value):
                        return result(kind, value)
        except (ImportError, OSError):
            pass
    if kind == "qr":
        detector = cv2.QRCodeDetector()
        value, _, _ = detector.detectAndDecode(frame)
        if value:
            values.add(value.strip())
            if first_valid_task and task_valid(value.strip()):
                return result(kind, value.strip())
        if hasattr(detector, "detectAndDecodeMulti"):
            ok, decoded, _, _ = detector.detectAndDecodeMulti(frame)
            if ok:
                values.update(v.strip() for v in decoded if v.strip())
                if first_valid_task:
                    for value in decoded:
                        if task_valid(value.strip()):
                            return result(kind, value.strip())
    try:
        from pyzbar.pyzbar import decode

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        views = barcode_views(gray) if kind == "barcode" else [gray]
        for view in views:
            for obj in decode(view):
                if (obj.type == "QRCODE") == (kind == "qr"):
                    try:
                        value = obj.data.decode("utf-8").strip()
                        if value:
                            values.add(value)
                    except UnicodeDecodeError:
                        continue
        if kind == "barcode" and not values:
            # 原灰度视图都失败才启用备用路径，禁止腐蚀条码。
            enhanced = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
            _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            for view in (enhanced, binary):
                view = cv2.copyMakeBorder(
                    view, 16, 16, 32, 32, cv2.BORDER_CONSTANT, value=255
                )
                for obj in decode(view):
                    if obj.type != "QRCODE":
                        try:
                            value = obj.data.decode("utf-8").strip()
                            if value:
                                values.add(value)
                        except UnicodeDecodeError:
                            continue
    except (ImportError, OSError):
        if kind == "barcode":
            raise RecognitionError("ZBAR MISSING")
    # 检测到多个不同任务码应缩小选区，不能随意选第一个。
    return result(kind, next(iter(values))) if len(values) == 1 else None


def read_moving_task_qr(frame):
    """运动扫码使用ZBar，解码图最大960×540。"""
    try:
        from pyzbar.pyzbar import ZBarSymbol, decode
    except (ImportError, OSError):
        raise RecognitionError("ZBAR MISSING")
    height, width = frame.shape[:2]
    scale = min(1.0, 960.0 / width, 540.0 / height)
    if scale < 1.0:
        frame = cv2.resize(
            frame,
            (int(round(width * scale)), int(round(height * scale))),
            interpolation=cv2.INTER_AREA,
        )
    gray = frame if len(frame.shape) == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    for symbol in decode(gray, symbols=[ZBarSymbol.QRCODE]):
        value = symbol.data.decode("utf-8", errors="replace").strip()
        if task_valid(value):
            return result("qr", value)
    return None


def read_shape(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    valid = []
    for contour in contours:
        area = cv2.contourArea(contour)
        x, y, w, h = cv2.boundingRect(contour)
        if area < max(100, frame.shape[0] * frame.shape[1] * 0.01):
            continue
        if (
            x <= 1
            or y <= 1
            or x + w >= frame.shape[1] - 1
            or y + h >= frame.shape[0] - 1
        ):
            continue
        valid.append(contour)
    if len(valid) != 1:
        return None
    contour = valid[0]
    perimeter = cv2.arcLength(contour, True)
    polygon = cv2.approxPolyDP(contour, 0.025 * perimeter, True)
    if not cv2.isContourConvex(polygon):
        return None
    n = len(polygon)
    value = None
    if n == 3:
        value = "TRIANGLE"
    elif n == 4:
        _, (w, h), _ = cv2.minAreaRect(contour)
        fill = cv2.contourArea(contour) / max(w * h, 1)
        if fill > 0.9:
            value = "SQUARE" if min(w, h) / max(w, h) > 0.9 else "RECTANGLE"
        else:
            value = "QUADRILATERAL"
    elif n == 5:
        value = "PENTAGON"
    elif n == 6:
        value = "HEXAGON"
    elif (
        n >= 7
        and 4 * np.pi * cv2.contourArea(contour) / max(perimeter * perimeter, 1) > 0.82
    ):
        value = "CIRCLE"
    return result("shape", value) if value else None


def read_color(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    scores = {}
    for code in COLOR_CALIBRATION.ranges():
        mask = color_mask(hsv, code)
        scores[code] = cv2.countNonZero(mask) / mask.size
    ranked = sorted(scores, key=scores.get, reverse=True)
    best, second = ranked[:2]
    # 所选区域应主要包含目标物料。
    if scores[best] < 0.55 or scores[best] - scores[second] < 0.15:
        return None
    return result("color", best, scores[best])


def read_text(frame, kind, language="eng+chi_sim"):
    try:
        import pytesseract

        config = "--psm 7"
        if kind == "digits":
            config += " -c tessedit_char_whitelist=0123456789"
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # OCR前不要将整幅1080p图反复放大到4K。
        scale = min(2.0, 1280.0 / gray.shape[1], 480.0 / gray.shape[0])
        if abs(scale - 1.0) > 0.01:
            gray = cv2.resize(
                gray,
                None,
                fx=scale,
                fy=scale,
                interpolation=cv2.INTER_CUBIC if scale > 1 else cv2.INTER_AREA,
            )
        gray = cv2.copyMakeBorder(gray, 12, 12, 12, 12, cv2.BORDER_CONSTANT, value=255)
        os.environ.setdefault("OMP_THREAD_LIMIT", "1")
        data = pytesseract.image_to_data(
            gray,
            lang="eng" if kind == "digits" else language,
            config=config,
            output_type=pytesseract.Output.DICT,
            timeout=3,
        )
    except RuntimeError as exc:
        if "timeout" in str(exc).lower():
            return None  # 单次慢识别不能中止整个实时测试。
        raise RecognitionError("OCR ERROR: " + str(exc)) from exc
    except (ImportError, OSError) as exc:
        raise RecognitionError("OCR UNAVAILABLE: " + str(exc)) from exc
    words, scores = [], []
    for text, confidence in zip(data["text"], data["conf"]):
        if text.strip():
            score = float(confidence)
            if score < 65:
                return None
            words.append(text.strip())
            scores.append(score / 100)
    value = "".join(words) if kind == "digits" else " ".join(words)
    if not value or (kind == "digits" and not re.fullmatch(r"[0-9]+", value)):
        return None
    return result(kind, value, min(scores))


class ObjectModel:
    """ONNX真实物料类别分类器；配置必须含预处理和有序标签，不附带模型，须使用本地验证模型。"""

    def __init__(self, config_path):
        if not config_path or not Path(config_path).is_file():
            raise RecognitionError("3D MODEL NEEDED")
        path = Path(config_path)
        self.config = json.loads(path.read_text(encoding="utf-8"))
        self.labels = self.config["labels"]
        if len(self.labels) < 2 or len(set(self.labels)) != len(self.labels):
            raise RecognitionError("3D CONFIG ERROR")
        if any(not re.fullmatch(r"[A-Z0-9_]{1,15}", label) for label in self.labels):
            raise RecognitionError("3D CONFIG ERROR")
        self.net = cv2.dnn.readNetFromONNX(str(path.parent / self.config["model"]))

    def recognize(self, frame):
        c = self.config
        image = cv2.resize(frame, tuple(c["size"])).astype(np.float32)
        if c["rgb"]:
            image = image[:, :, ::-1]
        image = (image * c["scale"] - np.asarray(c["mean"], np.float32)) / np.asarray(
            c["std"], np.float32
        )
        self.net.setInput(np.transpose(image, (2, 0, 1))[None].copy())
        scores = np.asarray(self.net.forward()).reshape(-1)
        if len(scores) != len(self.labels) or not np.isfinite(scores).all():
            raise RecognitionError("3D OUTPUT ERROR")
        if c["output"] == "logits":
            scores = np.exp(scores - scores.max())
            scores /= scores.sum()
        elif (
            c["output"] != "probabilities"
            or np.any(scores < 0)
            or abs(scores.sum() - 1) > 0.02
        ):
            raise RecognitionError("3D OUTPUT ERROR")
        order = np.argsort(scores)
        index = order[-1]
        if (
            scores[index] < c["threshold"]
            or scores[index] - scores[order[-2]] < c["margin"]
        ):
            return None
        return result("object3d", self.labels[index], float(scores[index]))


class Recognizer:
    def __init__(self, model_config=None, language="eng+chi_sim"):
        self.model_config = model_config
        self.language = language
        self.model = None

    def recognize(self, frame, kind):
        if kind in ("qr", "barcode"):
            return read_codes(frame, kind, getattr(self, "task_only", False))
        if kind == "shape":
            return read_shape(frame)
        if kind == "color":
            return read_color(frame)
        if kind in ("digits", "text"):
            return read_text(frame, kind, self.language)
        if kind == "object3d":
            if self.model is None:
                self.model = ObjectModel(self.model_config)
            return self.model.recognize(frame)
        raise RecognitionError("UNKNOWN MODE")


def scan_camera(
    command,
    camera="/dev/video1",
    roi=None,
    timeout=None,
    model_config=None,
    language="eng+chi_sim",
    task_only=False,
    on_frame=None,
    on_result=None,
    capture=None,
):
    kind = "qr" if task_only else KINDS[command]
    owns_capture = capture is None
    if owns_capture:
        capture = open_camera(camera, group="material" if kind == "color" else None)
    if not capture.isOpened():
        if owns_capture:
            capture.release()
        raise RecognitionError("CAMERA ERROR")
    recognizer = Recognizer(model_config, language)
    recognizer.task_only = task_only
    # 有效任务码或条码立即返回，OCR需要两次一致读数。
    stable = StableResult(
        1
        if task_only or kind == "barcode"
        else (2 if kind in ("digits", "text") else 3)
    )
    deadline = time.monotonic() + timeout if timeout is not None else float("inf")
    try:
        while time.monotonic() < deadline:
            ok, frame = capture.read()
            if not ok:
                raise RecognitionError("FRAME ERROR")
            if on_frame is not None:
                on_frame(frame)
            cropped = crop_roi(frame, roi)
            if task_only:
                found = None
                for code_kind in ("qr", "barcode"):
                    candidate = recognizer.recognize(cropped, code_kind)
                    if candidate and task_valid(candidate["value"]):
                        if on_result is not None:
                            on_result(candidate, frame)
                        return candidate, frame
            else:
                found = recognizer.recognize(cropped, kind)
            if stable.update(found["value"] if found else None):
                return found, frame
        raise RecognitionError("NO STABLE RESULT")
    finally:
        if owns_capture:
            capture.release()


def archive_result(found, frame, folder):
    """本地保存完整文本及证据，再发送有限长度串口报文。"""
    import uuid

    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    stem = time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]
    image_path = folder / (stem + ".png")
    ok, encoded = cv2.imencode(".png", frame)
    if not ok:
        raise RecognitionError("ARCHIVE ERROR")
    image_path.write_bytes(encoded.tobytes())
    record = dict(
        found, captured_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"), image=image_path.name
    )
    (folder / (stem + ".json")).write_text(
        json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=KINDS.values(), required=True)
    parser.add_argument("--image", type=Path)
    parser.add_argument("--camera", default="/dev/video1")
    parser.add_argument("--roi", type=int, nargs=4)
    parser.add_argument("--model-config", default=os.getenv("SWUST_3D_MODEL_CONFIG"))
    parser.add_argument("--language", default="eng+chi_sim")
    parser.add_argument("--archive", default="recognition_runs")
    args = parser.parse_args()
    try:
        if args.image:
            frame = cv2.imdecode(
                np.frombuffer(args.image.read_bytes(), np.uint8), cv2.IMREAD_COLOR
            )
            found = Recognizer(args.model_config, args.language).recognize(
                crop_roi(frame, args.roi), args.mode
            )
            if found is None:
                raise RecognitionError("NO RESULT")
        else:
            command = next(k for k, v in KINDS.items() if v == args.mode)
            camera = int(args.camera) if args.camera.isdigit() else args.camera
            found, frame = scan_camera(
                command,
                camera,
                args.roi,
                model_config=args.model_config,
                language=args.language,
            )
        print(
            json.dumps(
                archive_result(found, frame, args.archive), ensure_ascii=False, indent=2
            )
        )
    except (RecognitionError, OSError, ValueError, cv2.error) as exc:
        parser.exit(1, str(exc) + "\n")


if __name__ == "__main__":
    main()
