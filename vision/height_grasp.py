"""固定相机的射线与平行高度平面映射，以及旋转滑台逆解。"""

import math
from decimal import Decimal
from functools import lru_cache
import cv2
import numpy as np

# 滑台绝对位置单位mm，视觉与标定指令共用。
PUSH_MAX_MM = 190


class GraspDistanceError(ValueError):
    """图像有效但解算推出距离超出可用范围。"""


def polar_inverse(x_mm, y_mm, geometry):
    """根据物块相对旋转中心的位置，逆解旋转角和径向滑台距离。"""
    dx = float(x_mm) - geometry["pivot_x_mm"]
    dy = float(y_mm) - geometry["pivot_y_mm"]
    if dy <= 0:
        raise ValueError("目标不在旋转轴前方的抓取区域")
    radius = math.hypot(dx, dy)
    push = (radius - geometry["reach_offset_mm"]) / geometry["reach_per_push"]
    yaw = (
        geometry["yaw_center_deg"]
        + geometry["yaw_sign"] * math.degrees(math.atan2(dx, dy))
    ) % 360.0
    return dict(
        relative_x_mm=float(dx),
        relative_y_mm=float(dy),
        radius_mm=float(radius),
        push_mm=float(push),
        yaw_deg=float(yaw),
    )


def target_height_mm(config, color=None, height=None):
    """视觉顶面高度优先使用调用者传入值，其次按颜色保存值、原料区默认值和参考标定高度；夹爪下降量单独设置。"""
    by_color = config.get("target_height_by_color_mm", {})
    if not isinstance(by_color, dict):
        raise ValueError("各颜色目标高度配置无效")
    value = (
        height
        if height is not None
        else by_color.get(
            str(color), config.get("raw_object_height_mm", config["target_height_mm"])
        )
    )
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        raise ValueError("目标顶面高度必须是有限数值")
    camera_height = config["camera_height_mm"]
    if not 0 <= value < camera_height:
        raise ValueError("目标顶面高度必须低于摄像头")
    return float(value)


def pixel_at_reference_height(config, u, v, actual_height_mm):
    """输入校正后的圆心像素及实际顶面高度，转换为主控参考高度平面上的等效像素；只改视觉XY换算，不改电机下降量。"""
    if not all(math.isfinite(float(x)) for x in (u, v, actual_height_mm)):
        raise ValueError("视觉坐标或目标高度无效")
    camera_height = float(config["camera_height_mm"])
    reference_height = float(config["target_height_mm"])
    if (
        not 0 <= actual_height_mm < camera_height
        or not 0 <= reference_height < camera_height
    ):
        raise ValueError("目标高度必须低于摄像头")
    if actual_height_mm == reference_height:
        return float(u), float(v)
    ground_h = np.asarray(config["ground_h"], dtype=float)
    point = ground_h @ [u, v, 1]
    if not np.isfinite(point).all() or abs(point[2]) < 1e-9:
        raise ValueError("地面映射无效")
    ground = point[:2] / point[2]
    center = np.asarray([config["camera_x_mm"], config["camera_y_mm"]], dtype=float)
    # 同一XY不同高度满足：(G′−C)(H−参考高度)=(G−C)(H−实际高度)。
    equivalent_ground = center + (ground - center) * (
        camera_height - actual_height_mm
    ) / (camera_height - reference_height)
    inverse = np.linalg.inv(ground_h)
    encoded = inverse @ [equivalent_ground[0], equivalent_ground[1], 1]
    if not np.isfinite(encoded).all() or abs(encoded[2]) < 1e-9:
        raise ValueError("高度补偿像素无效")
    return float(encoded[0] / encoded[2]), float(encoded[1] / encoded[2])


def arm_xy_at_pose(config, push_mm, yaw_deg):
    """夹爪中心按实测主控推出量和旋转角投影到车身 XY（mm）。"""
    radius = config["reach_offset_mm"] + config["reach_per_push"] * push_mm
    angle = math.radians((yaw_deg - config["yaw_center_deg"]) / config["yaw_sign"])
    return (
        config["pivot_x_mm"] + radius * math.sin(angle),
        config["pivot_y_mm"] + radius * math.cos(angle),
    )


@lru_cache(maxsize=16)
def _fine_affine(rows):
    """只拟合位置残差，样本变化自动重拟合；升降及颜色圆心偏差不参与。一阶模型避免边缘过冲，稀疏或近共线数据保留局部修正。"""
    if len(rows) < 12:
        return None
    values = np.asarray(rows, dtype=float)
    design = np.column_stack((np.ones(len(rows)), values[:, :2] / 200.0))
    if np.linalg.matrix_rank(design) < 3 or np.linalg.cond(design) > 30:
        return None
    # 旧Jetson的NumPy不接受None；显式截断值兼容新旧最小二乘接口。

    cutoff = np.finfo(design.dtype).eps * max(design.shape)
    return np.linalg.lstsq(design, values[:, 2:], rcond=cutoff)[0]


def fine_offset(config, x_mm, y_mm, height_mm):
    """全局位置趋势与局部试夹各占一半，保留已教点；全局拟合只用高度差5mm以内样本，机械限位仍有效。"""
    local = np.asarray(_local_fine_offset(config, x_mm, y_mm, height_mm))
    same_height = [
        r
        for r in config.get("fine_grasp_samples", [])
        if abs(height_mm - r["height_mm"]) <= 5
    ]
    if any(
        math.hypot(x_mm - r["predicted_x_mm"], y_mm - r["predicted_y_mm"]) < 1e-6
        and abs(height_mm - r["height_mm"]) < 1e-6
        for r in same_height
    ):
        return tuple(local)
    rows = tuple(
        (
            float(r["predicted_x_mm"]),
            float(r["predicted_y_mm"]),
            float(r["actual_x_mm"] - r["predicted_x_mm"]),
            float(r["actual_y_mm"] - r["predicted_y_mm"]),
        )
        for r in same_height
    )
    model = _fine_affine(rows)
    if model is None:
        return tuple(local)
    trend = np.asarray([1, x_mm / 200.0, y_mm / 200.0]) @ model
    # 外推补偿不超过原实测残差范围；限制补偿幅度，不限制图像可选位置。

    bound = max(math.hypot(row[2], row[3]) for row in rows)
    norm = np.linalg.norm(trend)
    if norm > bound:
        trend *= bound / norm
    return tuple(0.5 * trend + 0.5 * local)


def _local_fine_offset(config, x_mm, y_mm, height_mm):
    """在密集实测区域内插值残差；边界外 100 mm 逐渐回到基础模型。"""
    samples = config.get("fine_grasp_samples", [])
    nearby = []
    for row in samples:
        distance = math.sqrt(
            (x_mm - row["predicted_x_mm"]) ** 2
            + (y_mm - row["predicted_y_mm"]) ** 2
            + (2 * (height_mm - row["height_mm"])) ** 2
        )
        if distance < 100:
            nearby.append((distance, row))
    if not nearby:
        return 0.0, 0.0
    nearby.sort(key=lambda pair: pair[0])
    if nearby[0][0] < 1e-6:
        row = nearby[0][1]
        return (
            row["actual_x_mm"] - row["predicted_x_mm"],
            row["actual_y_mm"] - row["predicted_y_mm"],
        )
    weighted = [((1 - d / 100) ** 2 / max(d, 1), row) for d, row in nearby[:4]]
    total = sum(w for w, _ in weighted)
    fade = 1 - nearby[0][0] / 100
    same_height = [r for r in samples if abs(height_mm - r["height_mm"]) <= 5]
    if len(same_height) >= 3:
        hull = cv2.convexHull(
            np.asarray(
                [[r["predicted_x_mm"], r["predicted_y_mm"]] for r in same_height],
                dtype=np.float32,
            )
        )
        if cv2.contourArea(hull) > 1:
            boundary_distance = cv2.pointPolygonTest(
                hull, (float(x_mm), float(y_mm)), True
            )
            fade = max(0.0, min(1.0, 1 + boundary_distance / 100))
    return (
        fade
        * sum(w * (r["actual_x_mm"] - r["predicted_x_mm"]) for w, r in weighted)
        / total,
        fade
        * sum(w * (r["actual_y_mm"] - r["predicted_y_mm"]) for w, r in weighted)
        / total,
    )


def compensated_pose(config, u, v, height_mm, input_undistorted=False):
    """先用物块顶面高度求 XY，再叠加附近成功试夹的实测修正。"""
    base = solve(config, u, v, height_mm, input_undistorted=input_undistorted)
    dx, dy = fine_offset(config, base["x_mm"], base["y_mm"], height_mm)
    if not dx and not dy:
        return dict(base, correction_x_mm=0.0, correction_y_mm=0.0)
    x, y = base["x_mm"] + dx, base["y_mm"] + dy
    polar = polar_inverse(x, y, config)
    if not config["yaw_min_deg"] <= polar["yaw_deg"] <= config["yaw_max_deg"]:
        raise ValueError("精细补偿后目标超出机械臂范围")
    if (
        not config["push_min_mm"]
        <= polar["push_mm"]
        <= min(config["push_max_mm"], PUSH_MAX_MM)
    ):
        raise GraspDistanceError(
            "精细补偿后推出%.1f超出[%s,%s]"
            % (
                polar["push_mm"],
                config["push_min_mm"],
                min(config["push_max_mm"], PUSH_MAX_MM),
            )
        )
    return dict(base, x_mm=x, y_mm=y, **polar, correction_x_mm=dx, correction_y_mm=dy)


def pixel_for_body_xy_at_reference(config, x_mm, y_mm):
    """把修正后车身 XY 编成现有 STM32 固定高度解算所需的去畸变像素。"""
    camera = np.asarray([config["camera_x_mm"], config["camera_y_mm"]], dtype=float)
    ground = camera + (np.asarray([x_mm, y_mm]) - camera) * config[
        "camera_height_mm"
    ] / (config["camera_height_mm"] - config["target_height_mm"])
    encoded = np.linalg.inv(np.asarray(config["ground_h"], dtype=float)) @ [
        ground[0],
        ground[1],
        1,
    ]
    if not np.isfinite(encoded).all() or abs(encoded[2]) < 1e-9:
        raise ValueError("精细补偿像素无效")
    return float(encoded[0] / encoded[2]), float(encoded[1] / encoded[2])


def fine_grid_plan(config, height_mm, input_undistorted=False):
    """整幅画面5×8网格，可达点可通过试夹记录。"""
    height_mm = target_height_mm(config, height=height_mm)
    samples = [
        r
        for r in config.get("fine_grasp_samples", [])
        if abs(r["height_mm"] - height_mm) <= 5
    ]
    occupied = {
        (min(4, int(r["u"] // 128)), min(7, int(r["v"] // 60))) for r in samples
    }
    rows = []
    for row in range(8):
        for col in range(5):
            u = 64 + 128 * col
            v = 30 + 60 * row
            try:
                solve(config, u, v, height_mm, input_undistorted=input_undistorted)
                reachable = True
                reason = ""
            except ValueError as exc:
                reachable = False
                reason = str(exc)
            rows.append(
                dict(
                    index=row * 5 + col + 1,
                    u=u,
                    v=v,
                    reachable=reachable,
                    sampled=reachable and (col, row) in occupied,
                    reason=reason,
                )
            )
    available = [r for r in rows if r["reachable"]]
    pending = [r for r in available if not r["sampled"]]
    if pending:
        if samples:
            # 优先选择未测区域中最大的空隙，不仅按行顺序取点。
            suggested = max(
                pending,
                key=lambda r: min(
                    (r["u"] - s["u"]) ** 2 + (r["v"] - s["v"]) ** 2 for s in samples
                ),
            )
        else:
            suggested = min(
                pending, key=lambda r: (r["u"] - 320) ** 2 + (r["v"] - 240) ** 2
            )
    else:
        suggested = None
    return dict(
        height_mm=height_mm,
        total=40,
        reachable=len(available),
        sampled=sum(r["sampled"] for r in available),
        sample_count=len(config.get("fine_grasp_samples", [])),
        suggested=suggested["index"] if suggested else None,
        points=rows,
    )


def calibrate(data):
    """按左上、右上、右下、左下输入四角车身坐标；地面z=0，单位mm。"""
    c = dict(data)
    corners = np.asarray(c["corners_xy_mm"], dtype=float)
    pixels = np.asarray(
        c.get("corners_uv", [[2, 0], [637, 0], [637, 479], [2, 479]]), dtype=float
    )
    if corners.shape != (4, 2) or pixels.shape != (4, 2):
        raise ValueError("四角必须按左上、右上、右下、左下填写二维坐标")
    if not np.isfinite(corners).all() or not np.isfinite(pixels).all():
        raise ValueError("四角坐标必须有限")
    for p in (corners, pixels):
        if (
            not cv2.isContourConvex(p.astype(np.float32))
            or abs(cv2.contourArea(p.astype(np.float32))) < 1
        ):
            raise ValueError("四角不能共线、交叉或重复")
    if np.any(pixels < 0) or np.any(pixels > [639, 479]):
        raise ValueError("角点必须来自640×480有效画面")
    if "sampled_pixel_hull" in c:
        hull = np.asarray(c["sampled_pixel_hull"], dtype=float)
        if (
            hull.ndim != 2
            or hull.shape[1] != 2
            or len(hull) < 3
            or not np.isfinite(hull).all()
            or np.any(hull < 0)
            or np.any(hull > [639, 479])
            or not cv2.isContourConvex(hull.astype(np.float32))
        ):
            raise ValueError("标定覆盖范围无效")
    keys = (
        "camera_x_mm",
        "camera_y_mm",
        "camera_height_mm",
        "target_height_mm",
        "pivot_x_mm",
        "pivot_y_mm",
        "reach_offset_mm",
        "reach_per_push",
        "yaw_center_deg",
        "yaw_sign",
        "push_min_mm",
        "push_max_mm",
        "yaw_min_deg",
        "yaw_max_deg",
    )
    for key in keys:
        value = c[key]
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
        ):
            raise ValueError(key + "必须是有限数值")
    if "grasp_lift_mm" in c:
        lift = c["grasp_lift_mm"]
        if (
            isinstance(lift, bool)
            or not isinstance(lift, (int, float))
            or not math.isfinite(lift)
            or not 0 <= lift <= 135
        ):
            raise ValueError("原料区固定下降量必须在0至135mm之间")
    else:
        for key in ("lift_zero_height_mm", "lift_per_mm"):
            value = c[key]
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError(key + "必须是有限数值")
        if c["lift_per_mm"] <= 0:
            raise ValueError("升降比例必须为正数")
    if (
        not 0 <= c["target_height_mm"] < c["camera_height_mm"]
        or c["reach_per_push"] <= 0
        or c["yaw_sign"] not in (-1, 1)
    ):
        raise ValueError("相机/目标高度、机械比例或旋转方向无效")
    if "raw_object_height_mm" in c:
        target_height_mm(c, height=c["raw_object_height_mm"])
    if not isinstance(c.get("target_height_by_color_mm", {}), dict):
        raise ValueError("各颜色目标高度配置无效")
    for color, height in c.get("target_height_by_color_mm", {}).items():
        if str(color) not in ("1", "2", "3", "4", "5", "6"):
            raise ValueError("目标高度颜色编号无效")
        target_height_mm(c, color, height)
    c["push_max_mm"] = min(c["push_max_mm"], PUSH_MAX_MM)
    if (
        not c["push_min_mm"] < c["push_max_mm"]
        or not c["yaw_min_deg"] < c["yaw_max_deg"]
    ):
        raise ValueError("机械范围的最小值必须小于最大值")
    h = cv2.getPerspectiveTransform(
        pixels.astype(np.float32), corners.astype(np.float32)
    )
    if not np.isfinite(h).all() or np.linalg.matrix_rank(h) < 3:
        raise ValueError("四角映射无效")
    if c.get("mapping_source") == "measured_plane" and "ground_h" in c:
        measured_h = np.asarray(c["ground_h"], dtype=float)
        if (
            measured_h.shape != (3, 3)
            or not np.isfinite(measured_h).all()
            or np.linalg.matrix_rank(measured_h) < 3
        ):
            raise ValueError("实测平面映射无效")
        projected = cv2.perspectiveTransform(
            pixels.reshape(-1, 1, 2).astype(np.float64), measured_h
        ).reshape(-1, 2)
        if np.max(np.linalg.norm(projected - corners, axis=1)) > 0.1:
            raise ValueError("四角与实测平面映射不一致；请重新采用平面映射")
        h = measured_h
    c.update(corners_uv=pixels.tolist(), ground_h=h.tolist())
    return c


def solve(c, u, v, height=None, input_undistorted=False):
    if not all(math.isfinite(x) for x in (u, v)):
        raise ValueError("目标像素无效")
    if input_undistorted and c.get("pixel_input") != "undistorted":
        raise ValueError(
            "冻结图已去畸变，但夹取映射使用原始像素；请重新标定或关闭网页去畸变"
        )
    if c.get("pixel_input") == "undistorted" and not input_undistorted:
        matrix = np.asarray(c["camera_matrix"], dtype=float)
        distortion = np.asarray(c["distortion"], dtype=float)
        point = cv2.undistortPoints(
            np.array([[[u, v]]], dtype=float), matrix, distortion, P=matrix
        )[0, 0]
        u, v = float(point[0]), float(point[1])
    hull = np.asarray(c.get("sampled_pixel_hull", c["corners_uv"]), np.float32)
    if not 0 <= u <= 639 or not 0 <= v <= 479:
        raise ValueError("目标不在640×480画面内")
    if (
        not c.get("full_frame_fit")
        and cv2.pointPolygonTest(hull, (float(u), float(v)), False) < 0
    ):
        raise ValueError("目标在标定点覆盖范围外；请将标定板移到该区域采集并验证")
    z = c["target_height_mm"] if height is None else height
    if not math.isfinite(z) or not 0 <= z < c["camera_height_mm"]:
        raise ValueError("目标高度必须低于摄像头")
    p = np.asarray(c["ground_h"]) @ [u, v, 1]
    if abs(p[2]) < 1e-9:
        raise ValueError("映射奇点")
    center = np.array([c["camera_x_mm"], c["camera_y_mm"]])
    xy = (
        center
        + (p[:2] / p[2] - center) * (c["camera_height_mm"] - z) / c["camera_height_mm"]
    )
    polar = polar_inverse(xy[0], xy[1], c)
    push = polar["push_mm"]
    yaw = polar["yaw_deg"]
    lift = (
        c["grasp_lift_mm"]
        if "grasp_lift_mm" in c
        else (c["lift_zero_height_mm"] - z) * c["lift_per_mm"]
    )
    violations = []
    push_outside = not c["push_min_mm"] <= push <= min(c["push_max_mm"], PUSH_MAX_MM)
    if push_outside:
        violations.append(
            "推出%.1f不在[%s,%s]"
            % (push, c["push_min_mm"], min(c["push_max_mm"], PUSH_MAX_MM))
        )
    if not c["yaw_min_deg"] <= yaw <= c["yaw_max_deg"]:
        violations.append(
            "机械臂角度%.1f不在[%s,%s]" % (yaw, c["yaw_min_deg"], c["yaw_max_deg"])
        )
    if not 0 <= lift <= 135:
        violations.append("升降%.1f不在[0,135]" % lift)
    if violations:
        error_type = (
            GraspDistanceError if push_outside and len(violations) == 1 else ValueError
        )
        raise error_type("目标超出机械臂可达范围，拒绝夹取：" + "；".join(violations))
    return dict(x_mm=float(xy[0]), y_mm=float(xy[1]), **polar, lift_mm=lift)


def _c_float_literal(value):
    # 保留原10位有效数字，导出普通小数而非科学计数法。
    text = format(Decimal("%.9e" % float(value)), "f")
    if "." in text:
        text = text.rstrip("0").rstrip(".")
    if "." not in text:
        text += ".0"
    return text + "f"


def header(c):
    c = calibrate(c)
    rows = [
        "#ifndef RAW_HEIGHT_CONFIG_H",
        "#define RAW_HEIGHT_CONFIG_H",
        "#define RAW_HEIGHT_CALIBRATED 1",
        "static const float raw_ground_h[9] = {"
        + ",".join(_c_float_literal(x) for x in np.asarray(c["ground_h"]).flat)
        + "};",
    ]
    if c.get("full_frame_fit"):
        rows.append("#define RAW_FULL_FRAME_FIT 1")
    for key in (
        "camera_x_mm",
        "camera_y_mm",
        "camera_height_mm",
        "target_height_mm",
        "pivot_x_mm",
        "pivot_y_mm",
        "reach_offset_mm",
        "reach_per_push",
        "yaw_center_deg",
        "yaw_sign",
        "lift_zero_height_mm",
        "lift_per_mm",
        "grasp_lift_mm",
        "push_min_mm",
        "push_max_mm",
        "yaw_min_deg",
        "yaw_max_deg",
    ):
        if key not in c:
            continue
        rows.append("#define RH_%s %s" % (key.upper(), _c_float_literal(c[key])))
    rows.append(
        "static const float raw_corner_uv[8] = {"
        + ",".join(_c_float_literal(x) for x in np.asarray(c["corners_uv"]).flat)
        + "};"
    )
    hull = np.asarray(c.get("sampled_pixel_hull", c["corners_uv"]), dtype=float)
    rows.append("#define RAW_SAMPLED_HULL_POINTS %d" % len(hull))
    rows.append(
        "static const float raw_sampled_hull_uv[%d] = {" % (2 * len(hull))
        + ",".join(_c_float_literal(x) for x in hull.flat)
        + "};"
    )
    return "\n".join(rows + ["#endif", ""])
