"""确认顶面圆心观测及保守的分颜色圆心补偿。"""

import math
import statistics
import numpy as np
import cv2


def match_center(candidates, u, v, color=None, radius_px=35):
    """用同一冻结图匹配手动顶面点；未指定颜色时选择最近圆并报告颜色，指定颜色时仍校验颜色。"""
    nearby = sorted(
        ((math.hypot(row["u"] - u, row["v"] - v), row) for row in candidates),
        key=lambda item: item[0],
    )
    nearby = [(distance, row) for distance, row in nearby if distance <= radius_px]
    if color is None:
        if nearby:
            distance, row = nearby[0]
            return dict(
                status="matched",
                auto_u=float(row["u"]),
                auto_v=float(row["v"]),
                error_px=round(distance, 2),
                detected_color=str(row["color"]),
            )
        return dict(
            status="missed",
            auto_u=None,
            auto_v=None,
            error_px=None,
            detected_color=None,
        )
    same = [
        (distance, row) for distance, row in nearby if str(row["color"]) == str(color)
    ]
    if same:
        distance, row = same[0]
        return dict(
            status="matched",
            auto_u=float(row["u"]),
            auto_v=float(row["v"]),
            error_px=round(distance, 2),
        )
    return dict(
        status="wrong_color" if nearby else "missed",
        auto_u=None,
        auto_v=None,
        error_px=None,
    )


def center_bias(config, color, u, v):
    """仅使用附近已确认样本，稀疏、不一致或过大的偏差不启用。"""
    rows = [
        row
        for row in config.get("material_center_samples", [])
        if row.get("status") == "matched"
        and str(row.get("color")) == str(color)
        and all(
            isinstance(row.get(key), (int, float)) and math.isfinite(row[key])
            for key in ("auto_u", "auto_v", "manual_u", "manual_v")
        )
    ]
    # 误选底环属于识别错误，不是顶面圆心偏差；选最近7个邻点前排除这类样本。

    rows = [
        row
        for row in rows
        if math.hypot(row["manual_u"] - row["auto_u"], row["manual_v"] - row["auto_v"])
        <= 8
    ]
    nearby = sorted(
        ((math.hypot(row["auto_u"] - u, row["auto_v"] - v), row) for row in rows),
        key=lambda item: item[0],
    )
    if not nearby or nearby[0][0] > 80:
        return 0.0, 0.0
    nearby = [row for distance, row in nearby if distance <= 160][:7]
    if len(nearby) < 3:
        return 0.0, 0.0
    offsets = [
        (row["manual_u"] - row["auto_u"], row["manual_v"] - row["auto_v"])
        for row in nearby
    ]
    du = float(statistics.median(item[0] for item in offsets))
    dv = float(statistics.median(item[1] for item in offsets))
    scatter = max(
        float(statistics.median(abs(item[index] - value) for item in offsets))
        for index, value in enumerate((du, dv))
    )
    if max(abs(du), abs(dv)) > 8 or scatter > 3:
        return 0.0, 0.0
    return du, dv


def select_top_candidate(rows, config):
    """同色近邻顶面与底环竞争时选顶面；高处目标沿地面射线投影更远，不允许其他物块替换最佳候选。"""
    # 完整顶面内部的反光纹理也可能被霍夫变换识别成小圆。
    # 仅当更大的同色圆具备完整外缘、连续亮度落差且质量不低时，
    # 才排除几何上被其包含的小圆；没有外缘证据的底环不能据此覆盖顶面。
    outer_faces = [row for row in rows
                   if row.get("support", 0) >= .9 and row.get("rim_contrast", 0) >= .2]
    candidates = [row for row in rows if not any(
        str(row["color"]) == str(outer["color"])
        and row["r"] < .8 * outer["r"]
        and row["quality"] <= outer["quality"]
        and math.hypot(row["u"] - outer["u"], row["v"] - outer["v"]) + row["r"] <= 1.1 * outer["r"]
        for outer in outer_faces)]
    rows = candidates or rows
    seed = max(rows, key=lambda row: row["quality"])
    required = ("ground_h", "camera_x_mm", "camera_y_mm")
    if any(key not in config for key in required):
        return seed
    h = np.asarray(config["ground_h"], dtype=float)
    try:
        projected = np.linalg.inv(h) @ [config["camera_x_mm"], config["camera_y_mm"], 1]
    except np.linalg.LinAlgError:
        return seed
    if not np.isfinite(projected).all() or abs(projected[2]) < 1e-9:
        return seed
    camera_u, camera_v = projected[:2] / projected[2]
    radial = np.asarray([seed["u"] - camera_u, seed["v"] - camera_v], dtype=float)
    radial /= max(float(np.linalg.norm(radial)), 1e-9)
    # 圆弧得分可能为负，负分乘0.65会抬高阈值并排除全部候选。

    quality_floor = seed["quality"] - 0.35 * abs(seed["quality"])
    nearby = [
        row
        for row in rows
        if str(row["color"]) == str(seed["color"])
        and row["r"] >= seed["r"] * 0.7
        and row["quality"] >= quality_floor
        and math.hypot(row["u"] - seed["u"], row["v"] - seed["v"]) <= seed["r"] * 2
        and abs((row["u"] - seed["u"]) * radial[1] - (row["v"] - seed["v"]) * radial[0])
        <= seed["r"] * 0.4
    ]
    # 实拍底环可能距顶面60～80像素；仅保留径向合理候选，并以顶面位移优先筛选。

    return max(
        nearby,
        default=seed,
        key=lambda row: (
            math.hypot(row["u"] - camera_u, row["v"] - camera_v)
            + 0.5 * seed["r"] * row["quality"]
            + seed["r"] * row.get("rim_contrast", 0.),
            row["quality"],
        ),
    )


def candidate_region_is_full(frame, row, color, mask_for_color, cache=None):
    """同色圆柱延伸出画面时拒绝该底环候选。"""
    u, v = round(row["u"]), round(row["v"])
    if not (0 <= u < frame.shape[1] and 0 <= v < frame.shape[0]):
        return False
    if row.get("partial"):
        # 圆心可能被夹爪遮住；验证露出圆弧和画面内完整顶面，不强制圆心像素有颜色。

        clearance = min(u, v, frame.shape[1] - 1 - u, frame.shape[0] - 1 - v)
        return (
            clearance > 1.2 * float(row["r"])
            and row.get("arc_fit_error", float("inf")) <= 1
            and row.get("support", 0) >= (10 if str(color) == "5" else 6) / 24.0
        )
    if str(color) == "5" and row.get("black_geometry"):
        # 几何验证已确认中性圆面及亮度边界，允许反光像素超出HSV阈值。

        return min(u, v, frame.shape[1] - 1 - u, frame.shape[0] - 1 - v) > 1.6 * float(
            row["r"]
        )
    # 缓存只属于本次图像，不能跨运动复用。
    # 同色多个圆共用一次昂贵的全幅连通域分析。
    if cache is None:
        cache = {}
    if "hsv" not in cache:
        cache["hsv"] = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    hsv = cache["hsv"]
    components = cache.setdefault("components", {})
    code = str(color)
    if code not in components:
        mask = mask_for_color(hsv, code, "material")
        _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        components[code] = (labels, stats)
    labels, stats = components[code]
    component = labels[v, u]
    if not component:
        # 单像素可能落在反光纹理或存档叠加的十字线上。只有完整外缘证据很强时
        # 才从中心邻域找同色连通域，随后仍检查是否触边，不能直接把背景当完整物块。
        if row.get('support', 0) >= .9 and row.get('rim_contrast', 0) >= .2:
            radius = max(2, round(float(row['r'])*.35))
            patch = labels[max(0,v-radius):v+radius+1, max(0,u-radius):u+radius+1]
            counts = np.bincount(patch.ravel())
            counts[0] = 0
            component = int(np.argmax(counts))
            if counts[component] < max(8, patch.size*.2):
                component = 0
        if not component:
            return int(hsv[v, u, 2]) >= 200 and int(hsv[v, u, 1]) <= 60
    x, y, w, h, area = stats[component]
    if area < math.pi * (row["r"] * 0.5) ** 2:
        return True
    if x > 0 and y > 0 and x + w < frame.shape[1] and y + h < frame.shape[0]:
        return True
    # 宽阈值可能将完整顶面与背景连通，仅允许画面内部这种情况；真实裁切顶面仍拒绝。

    clearance = min(u, v, frame.shape[1] - 1 - u, frame.shape[0] - 1 - v)
    if area <= 8 * math.pi * row["r"] ** 2 or clearance <= 2.5 * row["r"]:
        return False
    radius = float(row["r"])
    span = math.ceil(1.4 * radius)
    patch = hsv[
        max(0, v - span) : min(frame.shape[0], v + span + 1),
        max(0, u - span) : min(frame.shape[1], u + span + 1),
        1,
    ]
    yy, xx = np.ogrid[
        max(0, v - span) : min(frame.shape[0], v + span + 1),
        max(0, u - span) : min(frame.shape[1], u + span + 1),
    ]
    distance2 = (xx - u) ** 2 + (yy - v) ** 2
    face = distance2 < (0.7 * radius) ** 2
    surround = (distance2 > (1.05 * radius) ** 2) & (distance2 < (1.4 * radius) ** 2)
    face_saturation = float(np.median(patch[face]))
    # 红色背景例外额外检查饱和度，避免米色地面或标定板圆弧；独立物块和浅蓝保持原阈值。

    if str(color) == "1" and (face_saturation < 80 or row.get("coverage", 1) < 0.8):
        return False
    return face_saturation - float(np.median(patch[surround])) >= 10


_raw_observation_writer = None


def queue_raw_observation(frame, metadata, directory):
    """限量后台保存，用于排查错误抓取目标。"""
    global _raw_observation_writer
    if _raw_observation_writer is None:
        from station_failure_writer import StationFailureWriter
        from station_ring import save_station_failure

        _raw_observation_writer = StationFailureWriter(save_station_failure)
    return _raw_observation_writer.submit(frame, metadata, directory)
