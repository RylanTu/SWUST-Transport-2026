"""寻找地面中间印刷圆；小图生成候选，原分辨率拟合同心边缘，校正后保持主控粗精定位坐标原点。"""

import json
import os
import math
import uuid
from itertools import combinations
from pathlib import Path

import cv2
import numpy as np
from station_refinement import current_refinement


DEFAULT_TARGET = (340.0, 140.0)
LEGACY_COARSE_TARGET = (316.0, 238.0)
LEGACY_FINE_TARGET = (955.0, 519.0)
_undistort_key = None
_undistort_maps = None


def save_station_failure(frame, details, folder):
    """最多保留12组失败画面与元数据，坐标使用实际检测视图。"""
    if frame is None or os.getenv("SWUST_AUTO_SAVE_IMAGES", "1") == "0":
        return None
    directory = Path(folder)
    directory.mkdir(parents=True, exist_ok=True)
    stem = "station-" + uuid.uuid4().hex
    image_path = directory / (stem + ".jpg")
    if not cv2.imwrite(str(image_path), frame, [cv2.IMWRITE_JPEG_QUALITY, 92]):
        raise OSError("station failure image write failed")
    (directory / (stem + ".json")).write_text(
        json.dumps(dict(details, image=image_path.name), ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    records = sorted(
        directory.glob("station-*.json"),
        key=lambda path: path.stat().st_mtime_ns,
        reverse=True,
    )
    for record in records[12:]:
        stale_image = record.with_suffix(".jpg")
        if stale_image.exists():
            stale_image.unlink()
        record.unlink()
    return str(image_path)


def station_undistort(frame, matrix, distortion, roi=None):
    """用640×480标定内参校正原始像素，计入留边和裁剪；保留原采集分辨率，不放大工作像素后拟合，也不复用不同转角的地面单应映射。"""
    global _undistort_key, _undistort_maps
    height, width = frame.shape[:2]
    matrix = np.asarray(matrix, dtype=np.float64)
    distortion = np.asarray(distortion, dtype=np.float64)
    if (
        matrix.shape != (3, 3)
        or not np.isfinite(matrix).all()
        or not np.isfinite(distortion).all()
        or matrix[0, 0] <= 0
        or matrix[1, 1] <= 0
    ):
        raise ValueError("station camera calibration")
    if (height, width) == (2464, 3264):
        sx, sy = 3264 / 636, 2464 / 480
        transform = np.array(
            [[sx, 0, (sx - 1) / 2 - 2 * sx], [0, sy, (sy - 1) / 2], [0, 0, 1]]
        )
    elif (height, width) == (1080, 1920):
        # 工作视图两侧各裁240像素后按1/2.25缩放。
        transform = np.array(
            [[2.25, 0, 240 + (2.25 - 1) / 2], [0, 2.25, (2.25 - 1) / 2], [0, 0, 1]]
        )
    elif (height, width) == (480, 640):
        transform = np.eye(3)
    else:
        raise ValueError("station sensor size")
    native_matrix = transform @ matrix
    key = (height, width, native_matrix.tobytes(), distortion.tobytes())
    if key != _undistort_key:
        _undistort_maps = cv2.initUndistortRectifyMap(
            native_matrix,
            distortion,
            None,
            native_matrix,
            (width, height),
            cv2.CV_16SC2,
        )
        _undistort_key = key
    maps = _undistort_maps
    if roi is not None:
        left, top, output_width, output_height = roi
        if not (
            0 <= left <= width - output_width
            and 0 <= top <= height - output_height
            and output_width > 0
            and output_height > 0
        ):
            raise ValueError("station correction ROI")
        # 裁剪的是输出映射表而非源图，插值仍能读取裁剪边界外原始像素。

        maps = tuple(
            mapping[top : top + output_height, left : left + output_width]
            for mapping in maps
        )
    return cv2.remap(frame, *maps, cv2.INTER_LINEAR)


def _normalize_ring_lighting(gray, radius):
    """低成本估计缓慢光照变化，保留原图边缘像素。"""
    scale = min(1.0, 64.0 / max(gray.shape))
    size = (max(1, round(gray.shape[1] * scale)), max(1, round(gray.shape[0] * scale)))
    background = cv2.resize(gray, size, interpolation=cv2.INTER_AREA)
    background = cv2.GaussianBlur(background, (0, 0), max(1.0, radius * 0.35 * scale))
    background = cv2.resize(
        background, (gray.shape[1], gray.shape[0]), interpolation=cv2.INTER_LINEAR
    )
    return cv2.divide(gray, np.maximum(background, 1), scale=128)


def refine_ring_center(frame, circle):
    """清晰原图直接拟合，仅失败时重试地面纹理或不均匀光照处理。"""
    fitted, accepted = _refine_ring_center(frame, circle)
    if accepted or circle[2] <= 90:
        return fitted, accepted
    inner = (circle[0], circle[1], circle[2] * 0.8)
    # 清晰画面保留快速路径；重试仍须通过同心边缘、覆盖、残差和共圆心验证。

    retries = (
        (circle, True, False),
        (circle, False, True),
        (circle, True, True),
        (inner, False, False),
        (inner, True, False),
        (inner, False, True),
        (inner, True, True),
    )
    for seed, smooth, normalize in retries:
        fitted, accepted = _refine_ring_center(
            frame, seed, smooth_texture=smooth, normalize_lighting=normalize
        )
        if accepted:
            break
    return (fitted[0], fitted[1], circle[2]), accepted


def _printed_edge_support(gray, center, axes, angle, clipped):
    """印刷暗线两侧有亮像素，阴影边界通常只有一侧；检查角向覆盖，允许局部阴影及部分遮挡。"""
    theta = np.arange(64, dtype=np.float32) * (2 * np.pi / 64)
    rotation = math.radians(angle)
    a, b = axes[0] / 2, axes[1] / 2
    offset = max(3.0, math.sqrt(a * b) * 0.035)
    # 一次映射采样五条同心轨迹，保持双侧暗线判断并减少原图调用。

    delta = np.array((-2 * offset, -offset, 0, offset, 2 * offset))[:, None]
    x = (a + delta) * np.cos(theta)
    y = (b + delta) * np.sin(theta)
    map_x = center[0] + x * math.cos(rotation) - y * math.sin(rotation)
    map_y = center[1] + x * math.sin(rotation) + y * math.cos(rotation)
    valid = np.all(
        (map_x >= 0)
        & (map_x < gray.shape[1] - 1)
        & (map_y >= 0)
        & (map_y < gray.shape[0] - 1),
        axis=0,
    )
    samples = cv2.remap(
        gray, map_x.astype(np.float32), map_y.astype(np.float32), cv2.INTER_LINEAR
    ).astype(float)
    dark = valid & (samples[1:4].min(axis=0) + 4 < np.minimum(samples[0], samples[4]))
    sectors = np.unique(np.flatnonzero(dark) // 4)
    return len(sectors) >= (6 if clipped else 8)


def _occluded_ring_contours(edges, center, radius):
    """完整印刷边缘失败后才按半径分离破碎圆弧。"""
    ey, ex = np.nonzero(edges)
    distances = np.hypot(ex - center[0], ey - center[1])
    valid = (distances >= radius * 0.45) & (distances <= radius * 1.6)
    bins = np.bincount(
        np.round(distances[valid]).astype(int), minlength=int(radius * 1.6) + 3
    ).astype(float)
    smooth = np.convolve(bins, np.ones(3) / 3, mode="same")
    peaks = [
        i
        for i in range(1, len(smooth) - 1)
        if smooth[i] >= smooth[i - 1] and smooth[i] > smooth[i + 1] and smooth[i] > 5
    ]
    selected_peaks = []
    for peak in sorted(peaks, key=lambda i: smooth[i], reverse=True):
        if any(abs(peak - other) < max(3, radius * 0.04) for other in selected_peaks):
            continue
        selected_peaks.append(peak)
        band = valid & (np.abs(distances - peak) <= max(2, radius * 0.025))
        if np.count_nonzero(band) >= 40:
            yield np.column_stack((ex[band], ey[band])).astype(np.float32)[:, None, :]
        if len(selected_peaks) == 8:
            break


def _refine_ring_center(frame, circle, smooth_texture=False, normalize_lighting=False):
    """在原分辨率选区拟合露出的同心地面边缘；单圆面不足以证明地面圆环，椭圆容纳适度倾斜及遮挡；结果仍需地面映射。"""
    u, v, radius = circle
    height, width = frame.shape[:2]
    margin = int(math.ceil(radius * 1.65 + 8))
    left, top = max(0, int(u) - margin), max(0, int(v) - margin)
    right, bottom = min(width, int(u) + margin + 1), min(height, int(v) + margin + 1)
    gray = cv2.cvtColor(frame[top:bottom, left:right], cv2.COLOR_BGR2GRAY)
    if normalize_lighting:
        gray = _normalize_ring_lighting(gray, radius)
    # 原分辨率地面纹理会把印刷圆环拆成短轮廓；平滑尺度随半径调整，椭圆拟合仍用原像素。

    sigma = max(0.7, radius / 60 * 0.5) if smooth_texture else 0.7
    kernel = max(3, int(math.ceil(6 * sigma)) | 1) if smooth_texture else 3
    low, high = (10, 35) if normalize_lighting else (20, 70)
    edges = cv2.Canny(cv2.GaussianBlur(gray, (kernel, kernel), sigma), low, high)
    if (
        not smooth_texture
        and radius > 90
        and np.count_nonzero(edges) > edges.size * 0.04
    ):
        # 密集地面纹理先抑制再建轮廓，避免大量短轮廓拖慢串口回复。

        sigma = max(0.7, radius / 60)
        kernel = max(3, int(math.ceil(6 * sigma)) | 1)
        edges = cv2.Canny(cv2.GaussianBlur(gray, (kernel, kernel), sigma), 10, 35)
    contours = list(cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2])
    fits = []

    used_occluded = False

    def observed_contours():
        nonlocal used_occluded
        yield from contours
        # 若已有两个完整且分离的同心边缘，直接保留椭圆结果，不再扫描全部原图边缘作遮挡兜底。

        if any(
            math.hypot(a[0] - b[0], a[1] - b[1]) <= max(2, radius * 0.025)
            and abs(a[3] - b[3]) >= max(4, radius * 0.12)
            for a, b in combinations(fits, 2)
        ):
            return
        used_occluded = True
        yield from _occluded_ring_contours(edges, (u - left, v - top), radius)

    for contour in observed_contours():
        if len(contour) < 40:
            continue
        clipped = (
            u - radius < 0
            or u + radius >= width
            or v - radius < 0
            or v + radius >= height
        )
        if clipped:
            # 短弧的自由椭圆不稳定，改为用实测像素拟合圆；仍验证多个分离同心边缘，不能直接接受种子。

            points = contour[:, 0, :].astype(float)
            design = np.column_stack((2 * points, np.ones(len(points))))
            fit = np.linalg.lstsq(design, np.sum(points * points, axis=1), rcond=-1.0)[
                0
            ]
            cx, cy = float(fit[0]), float(fit[1])
            square = fit[2] + cx * cx + cy * cy
            if square <= 0:
                continue
            ew = eh = 2 * math.sqrt(square)
            angle = 0
        else:
            (cx, cy), (ew, eh), angle = cv2.fitEllipse(contour)
        if min(ew, eh) <= 0 or min(ew, eh) / max(ew, eh) < 0.6:
            continue
        fitted_radius = math.sqrt(ew * eh) / 2
        if not (0.45 * radius <= fitted_radius <= 1.6 * radius):
            continue
        # 候选圆受物块遮挡可偏离真实圆心；这里仅限制搜索范围，不是验收精度。
        # 允许外侧地面圆环纠正种子，后续仍须通过残差、覆盖率及多半径同心验证。
        if math.hypot(cx + left - u, cy + top - v) > max(4, radius * 0.25):
            continue
        points = contour[:, 0, :].astype(float) - (cx, cy)
        theta = math.radians(angle)
        x = (points[:, 0] * math.cos(theta) + points[:, 1] * math.sin(theta)) / (ew / 2)
        y = (-points[:, 0] * math.sin(theta) + points[:, 1] * math.cos(theta)) / (
            eh / 2
        )
        sectors = (
            np.floor((np.arctan2(y, x) + np.pi) * 16 / (2 * np.pi)).astype(int) % 16
        )
        residual = float(np.sqrt(np.mean((np.hypot(x, y) - 1) ** 2)) * fitted_radius)
        # 边界裁切与图内遮挡分开处理；仅裁切允许更短圆弧，仍须验证半径、共圆心、种子距离和残差。

        clipped = (
            u - radius < 0
            or u + radius >= width
            or v - radius < 0
            or v + radius >= height
        )
        required_sectors = 6 if clipped else 10
        if len(np.unique(sectors)) < required_sectors or residual > max(
            1.5, radius * 0.012
        ):
            continue
        if not _printed_edge_support(gray, (cx, cy), (ew, eh), angle, clipped):
            continue
        fits.append((cx + left, cy + top, len(contour), fitted_radius))
    if len(fits) < 2:
        return circle, False
    fits = np.asarray(fits)
    tolerance = max(2, radius * 0.025)
    clusters = [
        np.hypot(fits[:, 0] - x, fits[:, 1] - y) <= tolerance for x, y in fits[:, :2]
    ]
    # 单物块的Canny也会产生双轮廓；要求不同同心半径，而不是同一边界的两个轮廓。

    clusters = [
        mask
        for mask in clusters
        if np.count_nonzero(mask) >= 2
        and np.ptp(fits[mask, 3]) >= max(4, radius * 0.12)
    ]
    if not clusters:
        return circle, False
    chosen = max(
        clusters,
        key=lambda mask: (float(fits[mask, 3].max()), float(fits[mask, 2].sum())),
    )
    # 内边缘可能来自高处物块；同心组验证后用露出的地面外边缘求圆心。

    outer = chosen & (fits[:, 3] >= fits[chosen, 3].max() * 0.85)
    center = np.average(fits[outer, :2], axis=0, weights=fits[outer, 2])
    # 极坐标搜索的半径必须来自已验证的印刷边缘，而非受遮挡影响的霍夫种子。
    # 种子过大时沿错误半径搜索会把圆心拉向物块阴影。
    result = (float(center[0]), float(center[1]), radius)
    if current_refinement() == "polar" and frame.shape[:2] == (1080, 1440) and not clipped:
        # 半径分带会继承种子误差；用多条印刷暗线的角向中位数重新定位。
        # 不改变五帧验收，也不把历史帧圆心当作当前观测。
        from station_ring_polar import polar_center
        observed = (result[0], result[1], float(fits[chosen, 3].max()))
        refined, supported = polar_center(frame, observed)
        if supported:
            return (refined[0], refined[1], radius), True
        # 极坐标模式不能在印刷暗线证据不足时退回未经细化的偏心解。
        return circle, False
    return result, True


def load_station_target(path=None):
    """使用原料标定页面保存的同一640×480目标点。"""
    location = Path(path or Path(__file__).with_name("raw_calibration_settings.json"))
    if not location.exists():
        return DEFAULT_TARGET
    data = json.loads(location.read_text(encoding="utf-8"))
    target = (float(data["center_u"]), float(data["center_v"]))
    if not all(math.isfinite(value) for value in target) or not (
        0 <= target[0] <= 639 and 0 <= target[1] <= 479
    ):
        raise ValueError("invalid station target")
    return target


def fine_station_roi(shape, target=DEFAULT_TARGET):
    """原图裁剪矩形，使共用目标落在精定位协议原点。"""
    if shape[:2] != (2464, 3264):
        raise ValueError("station sensor size")
    resized_width = round(3264 * 480 / 2464)
    left_pad = (640 - resized_width) // 2
    sensor_x = (target[0] - left_pad + 0.5) * 3264 / resized_width - 0.5
    sensor_y = (target[1] + 0.5) * 2464 / 480 - 0.5
    left = round(sensor_x - LEGACY_FINE_TARGET[0])
    top = round(sensor_y - LEGACY_FINE_TARGET[1])
    if not (0 <= left <= 3264 - 1920 and 0 <= top <= 2464 - 1080):
        raise ValueError("station target outside fine view")
    return left, top, 1920, 1080


def fine_station_crop(frame, target=DEFAULT_TARGET):
    """将共用工作目标放到主控精定位报文原点。"""
    left, top, width, height = fine_station_roi(frame.shape, target)
    return frame[top : top + height, left : left + width]


def coarse_packet_center(center, target=DEFAULT_TARGET):
    """将实测圆心编码到原主控粗定位原点。"""
    # 旧NumPy的round可能返回浮点，显式转整数以保证协议坐标字段为4位。

    u = int(round(float(center[0]) + LEGACY_COARSE_TARGET[0] - target[0]))
    v = int(round(float(center[1]) + LEGACY_COARSE_TARGET[1] - target[1]))
    if not (0 <= u <= 9999 and 0 <= v <= 9999):
        raise ValueError("station packet coordinate")
    return u, v


def clipped_ring_search(circles):
    """用两个实测圆把出框第三圆带回画面，不判定对齐；不要求两圆同在画面左侧或右侧。"""
    if len(circles) != 2:
        return None
    left, right = sorted(circles, key=lambda row: row[0])
    spacing = math.hypot(right[0] - left[0], right[1] - left[1])
    radius = max(left[2], right[2])
    if not 120 <= spacing <= 280 or min(left[2], right[2]) <= 0:
        return None
    if (
        radius / min(left[2], right[2]) > 1.9
        or abs(right[1] - left[1]) > spacing * 0.35
    ):
        return None
    missing_left, missing_right = 2 * left[0] - right[0], 2 * right[0] - left[0]
    outside_left, outside_right = missing_left < 0, missing_right > 639
    if outside_left == outside_right:
        return None
    overhang = -missing_left if outside_left else missing_right - 639
    if overhang > radius * 1.5:
        return None
    distance = (overhang + radius + 8) * 1.1805555
    return dict(
        kind="search",
        search_axis="x",
        search_mm=-distance if outside_left else distance,
        u=left[0] if outside_left else right[0],
        v=(left[1] + right[1]) / 2,
        r=radius,
        line_angle_deg=math.degrees(math.atan2(right[1] - left[1], right[0] - left[0])),
        circles=circles,
    )


def _station_triples(circles, target):
    """按现有间距与平行检查给实测三圆组合排序。"""
    triples = []
    for left, middle, right in combinations(sorted(circles, key=lambda row: row[0]), 3):
        first = math.hypot(middle[0] - left[0], middle[1] - left[1])
        second = math.hypot(right[0] - middle[0], right[1] - middle[1])
        if not (120 <= first <= 280 and 120 <= second <= 280):
            continue
        if (
            abs(first - second) > 45
            or max(left[2], middle[2], right[2]) / min(left[2], middle[2], right[2])
            > 1.9
        ):
            continue
        points = np.array([left[:2], middle[:2], right[:2]], dtype=np.float32)
        vx, vy, cx, cy = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        if vx < 0:
            vx, vy = -vx, -vy
        residual = np.abs((points[:, 0] - cx) * vy - (points[:, 1] - cy) * vx)
        if float(residual.max()) > max(6, 0.04 * (first + second) / 2):
            continue
        angle = math.degrees(math.atan2(float(vy), float(vx)))
        if abs(angle) > 20:
            continue
        score = (
            abs(first - second)
            + 4 * float(residual.sum())
            + 0.25 * math.hypot(middle[0] - target[0], middle[1] - target[1])
        )
        triples.append((score, (left, middle, right), angle))
    return triples


def _station_seed_order(circles, target):
    """优先搜索可能的圆环连线，各种子仍需原边缘拟合；文字数字种子先分组，候选连线失败后仍搜索其余种子。"""
    groups = []
    for index, circle in enumerate(circles):
        group = next(
            (
                g
                for g in groups
                if math.hypot(circle[0] - g[0][0], circle[1] - g[0][1]) < 20
            ),
            None,
        )
        if group is None:
            groups.append((circle, [index]))
        else:
            group[1].append(index)
    proposals = _station_triples([group[0] for group in groups], target)
    if not proposals:
        return circles, None
    guide = min(proposals, key=lambda row: row[0])[1]
    first = [index for group in groups if group[0] in guide for index in group[1]]
    indices = set(first)
    return [circles[index] for index in first] + [
        row for index, row in enumerate(circles) if index not in indices
    ], guide


def _threshold_ring_candidates(gray):
    """自适应黑白阈值找种子；数字、阴影和遮挡仍由原图同心边缘验证。"""
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    mask = cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, 41, 9
    )
    candidates = []
    for contour in cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2]:
        if len(contour) < 40 or cv2.contourArea(contour) < 700:
            continue
        (x, y), (w, h), angle = cv2.fitEllipse(contour)
        if min(w, h) <= 0 or min(w, h) / max(w, h) < 0.65:
            continue
        radius = math.sqrt(w * h) / 2
        if not 28 <= radius <= 85:
            continue
        points = contour[:, 0, :].astype(float) - (x, y)
        theta = math.radians(angle)
        u = (points[:, 0] * math.cos(theta) + points[:, 1] * math.sin(theta)) / (w / 2)
        v = (-points[:, 0] * math.sin(theta) + points[:, 1] * math.cos(theta)) / (h / 2)
        residual = float(np.sqrt(np.mean((np.hypot(u, v) - 1) ** 2)) * radius)
        if residual <= 3:
            candidates.append((float(x), float(y), radius))
    selected = []
    for row in sorted(candidates, key=lambda r: -r[2]):
        if not any(math.hypot(row[0] - p[0], row[1] - p[1]) < 20 for p in selected):
            selected.append(row)
    if len(selected) == 2:
        a, b = sorted(selected, key=lambda row: row[0])
        spacing = math.hypot(b[0] - a[0], b[1] - a[1])
        radius = (a[2] + b[2]) / 2
        if 300 <= spacing <= 500 and abs(b[1] - a[1]) <= 60:
            # 两侧环提供中间圆的搜索种子，绝不直接作为检测结果。
            selected.append(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, radius))
        elif 120 <= spacing <= 280 and abs(b[1] - a[1]) <= 60:
            for anchor, other in ((a, b), (b, a)):
                x, y = 2 * anchor[0] - other[0], 2 * anchor[1] - other[1]
                if -radius * 0.65 <= x <= gray.shape[1] + radius * 0.65 and (
                    x - radius < 0 or x + radius >= gray.shape[1]
                ):
                    selected.append((x, y, radius))
    return selected[:16]


def find_station_center(
    frame,
    fine=False,
    target=DEFAULT_TARGET,
    previous=None,
    diagnostics=None,
    native_refine=True,
    local_only=False,
    prefilter=True,
    seed_rows=None,
    retry_lighting=True,
    fast_search=True,
    fast_only=False,
):
    """小图搜索后用采集原像素拟合；精坐标保留1920×1080裁剪体系，粗坐标保持640×480体系。"""
    # 重试从完整采集图重新进入，不能把1080p的1440宽裁剪图再次当原图。
    source_frame = frame
    shape = frame.shape[:2]
    if diagnostics is not None:
        diagnostics["ground_rings"] = 0
    if fine:
        if shape != (1080, 1920):
            raise ValueError("station frame size")
        view = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)
        sx = sy = 3.0
        pad = 0
        target = (
            (LEGACY_FINE_TARGET[0] + 0.5) / sx - 0.5,
            (LEGACY_FINE_TARGET[1] + 0.5) / sy - 0.5,
        )
    elif shape == (2464, 3264):
        view = cv2.copyMakeBorder(
            cv2.resize(frame, (636, 480), interpolation=cv2.INTER_AREA),
            0,
            0,
            2,
            2,
            cv2.BORDER_CONSTANT,
        )
        sx, sy, pad = 3264 / 636, 2464 / 480, 2
    elif shape == (1080, 1920):
        # 三圆USB相机原生1080p：与working_frame一致，居中裁1440宽。
        # 保留裁剪原像素供圆环精拟合，输出仍为640×480工作坐标。
        frame = frame[:, 240:1680]
        view = cv2.resize(frame, (640, 480), interpolation=cv2.INTER_AREA)
        sx = sy = 2.25
        pad = 0
    elif shape == (480, 640):
        view = frame
        sx = sy = 1.0
        pad = 0
    else:
        raise ValueError("station frame size")
    gray = cv2.cvtColor(view, cv2.COLOR_BGR2GRAY)
    # 原图粗搜索采用阈值快路径；精定位的小图确认实测使用旧路径更快。
    if (
        fast_search
        and native_refine
        and not fine
        and previous is None
        and seed_rows is None
        and retry_lighting
    ):
        seeds = _threshold_ring_candidates(gray)
        if len(seeds) >= 2:
            quick = find_station_center(
                source_frame,
                target=target,
                diagnostics=diagnostics,
                native_refine=native_refine,
                prefilter=False,
                seed_rows=seeds,
                retry_lighting=False,
                fast_search=False,
            )
            if quick is not None:
                if diagnostics is not None:
                    diagnostics["candidate_method"] = "adaptive_contour"
                return quick
        if diagnostics is not None:
            diagnostics["candidate_method"] = "hough_fallback"
    # 启动前两帧只试已验证的轮廓路径，失败交给下一张新图。
    # 后续帧仍走原有全图/光照兜底；不放宽圆环几何验收。
    if fast_only and not fine and previous is None and seed_rows is None:
        if diagnostics is not None:
            diagnostics["candidate_method"] = "fast_deferred"
        return None
    gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
    gray = cv2.GaussianBlur(gray, (9, 9), 2)
    if not retry_lighting:
        # 缺少真实地面环证据时才重试光照归一化；同心边缘和三圆验证保持不变。

        gray = _normalize_ring_lighting(gray, 60)

    def lighting_fallback():
        if not retry_lighting or fine:
            return None
        return find_station_center(
            source_frame,
            target=target,
            diagnostics=diagnostics,
            native_refine=native_refine,
            prefilter=False,
            retry_lighting=False,
        )

    def detect(image, offset=(0, 0)):
        candidates = []
        # 大地面外环单独搜索，避免强物块顶面通过最小圆心距离抑制外环。

        for minimum, maximum in ((45, 80), (28, 68)):
            found = cv2.HoughCircles(
                image,
                cv2.HOUGH_GRADIENT,
                dp=1.4,
                minDist=100,
                param1=90,
                param2=34 if retry_lighting else 28,
                minRadius=minimum,
                maxRadius=maximum,
            )
            if found is not None:
                candidates.extend(
                    (float(x) + offset[0], float(y) + offset[1], float(r))
                    for x, y, r in found[0][:16]
                )
        return candidates

    circles = list(seed_rows) if seed_rows is not None else []
    # 短裁切圆弧对种子敏感，应重新全搜；只跟踪完整入框且已验证的三圆。

    coarse_tracking = (
        not fine
        and previous is not None
        and len(previous) == 3
        and all(r < x < 640 - r and r < y < 480 - r for x, y, r in previous)
    )
    if fine and previous is not None:
        x, y = (previous[0] + 0.5) / sx - 0.5, (previous[1] + 0.5) / sy - 0.5
        # dp=1.4时选区起点对齐7像素网格，与全幅圆检测网格一致。

        left, top = max(0, (int(x) - 110) // 7 * 7), max(0, (int(y) - 110) // 7 * 7)
        right, bottom = min(gray.shape[1], int(x) + 111), min(
            gray.shape[0], int(y) + 111
        )
        if right > left and bottom > top:
            circles = detect(gray[top:bottom, left:right], (left, top))
    if coarse_tracking:
        circles = [tuple(row) for row in previous]
    if not circles and not (fine and previous is not None and local_only):
        circles = detect(gray)
    if (
        prefilter
        and native_refine
        and not fine
        and shape == (2464, 3264)
        and len(circles) > 6
        and not coarse_tracking
    ):
        # 只有噪声搜索增加筛选；复用已有种子，清晰三圆不重复检测。

        guide = find_station_center(
            source_frame, target=target, native_refine=False, seed_rows=circles
        )
        if (
            guide is not None
            and guide.get("kind", "center") == "center"
            and all(r < x < 640 - r and r < y < 480 - r for x, y, r in guide["circles"])
        ):
            return find_station_center(
                source_frame,
                target=target,
                previous=guide["circles"],
                diagnostics=diagnostics,
                native_refine=True,
                prefilter=False,
            )
    if fine:
        anchor = (
            ((previous[0] + 0.5) / sx - 0.5, (previous[1] + 0.5) / sy - 0.5)
            if previous is not None
            else target
        )
        # 原分辨率拟合前先拒绝距离过远的候选。
        circles = [
            row
            for row in circles
            if abs(row[0] - target[0]) <= 104 and abs(row[1] - target[1]) <= 104
        ]
        circles.sort(
            key=lambda row: (row[0] - anchor[0]) ** 2 + (row[1] - anchor[1]) ** 2
        )
    if not circles:
        return lighting_fallback()
    guide = None
    if not fine and not coarse_tracking:
        circles, guide = _station_seed_order(circles, target)
    refined_count = 0
    refined = []
    for x, y, r in circles:
        # 两次半径搜索不能重复拟合同一已接受同心组；失败种子仍允许尝试其他边缘。

        if any(math.hypot(x - row[0], y - row[1]) < 20 for row in refined):
            continue
        if not fine and len(refined) == 2 and clipped_ring_search(refined) is not None:
            # 两个实测地面圆已定义连线；邻圆出框时跳过远处文字和夹爪种子，沿线候选仍须通过实际边缘验证。

            a, b = refined
            dx, dy = b[0] - a[0], b[1] - a[1]
            spacing = math.hypot(dx, dy)
            distance = abs((x - a[0]) * dy - (y - a[1]) * dx) / spacing
            if distance > max(24, spacing * 0.15):
                if diagnostics is not None:
                    diagnostics["two_ring_skipped"] = (
                        diagnostics.get("two_ring_skipped", 0) + 1
                    )
                continue
        native = ((x - pad + 0.5) * sx - 0.5, (y + 0.5) * sy - 0.5, r * (sx + sy) / 2)
        # 校正小图验证连线；精定位只在原始像素上细化选中的中间圆。

        fitted, accepted = refine_ring_center(
            frame if native_refine else view, native if native_refine else (x, y, r)
        )
        if not accepted:
            continue
        # 两轮搜索可能命中同一个同心组；保留外半径候选，不能凑出虚假的三圆。

        point = (
            ((fitted[0] + 0.5) / sx - 0.5 + pad, (fitted[1] + 0.5) / sy - 0.5, r)
            if native_refine
            else (fitted[0], fitted[1], r)
        )
        duplicate = next(
            (
                i
                for i, row in enumerate(refined)
                if math.hypot(point[0] - row[0], point[1] - row[1]) < 20
            ),
            None,
        )
        if duplicate is not None:
            if r > refined[duplicate][2]:
                refined[duplicate] = point
            continue
        refined_count += 1
        refined.append(point)
        if (
            guide is not None
            and len(refined) == 3
            and all(
                any(
                    math.hypot(row[0] - seed[0], row[1] - seed[1]) < 20
                    for row in refined
                )
                for seed in guide
            )
            and _station_triples(refined, target)
        ):
            # 三圆已在当前帧实测确认，不再拟合数字、文字或同环其他边缘。

            break
        if (
            fine
            and abs(point[0] - target[0]) <= 100
            and abs(point[1] - target[1]) <= 100
        ):
            break  # 只拟合最近的已验证原图圆，不拟合无关选区。
    if coarse_tracking and len(refined) != 3:
        # 跟踪限定在本次请求并用当前像素验证，圆移走或消失立即恢复全幅搜索。

        return find_station_center(
            source_frame,
            fine=False,
            target=target,
            diagnostics=diagnostics,
            native_refine=native_refine,
            prefilter=False,
        )
    # 两个实测圆可给出第三个裁切圆的搜索位置，但实际同心圆弧拟合通过后才加入连线。

    if not fine and len(refined) == 2:
        first, second = sorted(refined, key=lambda row: row[0])
        spacing = math.hypot(second[0] - first[0], second[1] - first[1])
        if 120 <= spacing <= 280 and abs(second[1] - first[1]) <= 60:
            for anchor, other in ((first, second), (second, first)):
                x, y = 2 * anchor[0] - other[0], 2 * anchor[1] - other[1]
                r = anchor[2]
                if not (-r * 0.8 < x < r or 640 - r < x < 640 + r * 0.8):
                    continue
                for offset in (0, -r * 0.12, r * 0.12):
                    native = (
                        (x + offset - pad + 0.5) * sx - 0.5,
                        (y + 0.5) * sy - 0.5,
                        r * (sx + sy) / 2,
                    )
                    fitted, accepted = refine_ring_center(
                        frame if native_refine else view,
                        native if native_refine else (x + offset, y, r),
                    )
                    if not accepted:
                        continue
                    point = (
                        (
                            (fitted[0] + 0.5) / sx - 0.5 + pad,
                            (fitted[1] + 0.5) / sy - 0.5,
                            r,
                        )
                        if native_refine
                        else (fitted[0], fitted[1], r)
                    )
                    if any(
                        math.hypot(point[0] - row[0], point[1] - row[1]) < 20
                        for row in refined
                    ):
                        continue
                    refined.append(point)
                    refined_count += 1
                    break
    if current_refinement() == 'polar' and not fine and not _station_triples(refined, target):
        # 中间圆被物块/反光干扰时，两端实测圆只提供搜索种子。
        # 必须重新拟合当前帧的中间印刷圆环；绝不把两端中点直接当作观测结果。
        for first, second in combinations(tuple(refined), 2):
            spacing = math.hypot(second[0] - first[0], second[1] - first[1])
            if not (240 <= spacing <= 560) or abs(second[1] - first[1]) > 120:
                continue
            x, y = (first[0] + second[0]) / 2, (first[1] + second[1]) / 2
            r = min(first[2], second[2])
            seed = ((x - pad + .5) * sx - .5, (y + .5) * sy - .5,
                    r * (sx + sy) / 2) if native_refine else (x, y, r)
            fitted, accepted = refine_ring_center(frame if native_refine else view, seed)
            if not accepted:
                continue
            point = (((fitted[0] + .5) / sx - .5 + pad,
                      (fitted[1] + .5) / sy - .5, r)
                     if native_refine else (fitted[0], fitted[1], r))
            if _station_triples([first, point, second], target):
                refined.append(point)
                refined_count += 1
                break
    circles = sorted(refined, key=lambda row: row[0])
    if diagnostics is not None:
        diagnostics["ground_rings"] = len(circles)
    if not circles:
        return lighting_fallback()
    if fine:
        near = [
            circle
            for circle in circles
            if abs(circle[0] - target[0]) <= 100 and abs(circle[1] - target[1]) <= 100
        ]
        if not near:
            return None
        anchor = (
            ((previous[0] + 0.5) / sx - 0.5, (previous[1] + 0.5) / sy - 0.5)
            if previous is not None
            else target
        )
        center = min(
            near, key=lambda row: (row[0] - anchor[0]) ** 2 + (row[1] - anchor[1]) ** 2
        )
    else:
        triples = _station_triples(circles, target)
        if not triples:
            return clipped_ring_search(circles)
        _, selected, angle = min(triples, key=lambda row: row[0])
        circles = list(selected)
        center = selected[1]
    # 全幅粗定位换回工作坐标，精定位直接编码原图裁剪坐标，不缩放后拟合。

    scale = 3.0 if fine else 1.0
    result = dict(
        u=(center[0] + 0.5) * scale - 0.5,
        v=(center[1] + 0.5) * scale - 0.5,
        r=center[2] * scale,
        refined_candidates=refined_count,
        circles=[
            ((x + 0.5) * scale - 0.5, (y + 0.5) * scale - 0.5, r * scale)
            for x, y, r in circles
        ],
    )
    if not fine:
        result["line_angle_deg"] = angle
    return result


def station_coarse_packet(center, target=DEFAULT_TARGET):
    """原9位定位数据后追加带符号的一位小数连线角。"""
    if center.get("kind") == "search":
        distance = float(center["search_mm"])
        if not math.isfinite(distance) or abs(distance) > 999.9:
            raise ValueError("station search distance")
        axis = center.get("search_axis", "x")
        if axis not in ("x", "y"):
            raise ValueError("station search axis")
        code = "V" if axis == "y" else "S"
        # 类型3表示寻找圆环，不能视为中间圆已对齐。
        return f"000000003{code}{'+' if distance >= 0 else '-'}{int(round(abs(distance)*10)):04d}"
    u, v = coarse_packet_center((center["u"], center["v"]), target)
    angle = float(center["line_angle_deg"])
    if not math.isfinite(angle):
        raise ValueError("station line angle")
    tenths = round(abs(angle) * 10)
    if tenths > 9999:
        raise ValueError("station line angle")
    return f'{u:04d}{v:04d}2A{"-" if angle < 0 else "+"}{tenths:04d}'


def station_fine_packet(center):
    """15字节精定位数据，含原图圆心及同帧三圆角度。"""
    u, v = int(round(float(center["u"]))), int(round(float(center["v"])))
    angle = float(center["line_angle_deg"])
    if not (0 <= u <= 9999 and 0 <= v <= 9999 and math.isfinite(angle)):
        raise ValueError("station fine observation")
    tenths = int(round(abs(angle) * 10))
    if tenths > 9999:
        raise ValueError("station fine angle")
    return "%04d%04d2A%s%04d" % (u, v, "-" if angle < 0 else "+", tenths)


def station_joint_center(
    full_frame,
    fine_frame,
    target=DEFAULT_TARGET,
    previous=None,
    line_previous=None,
    diagnostics=None,
):
    """同帧小图确认方向，原图只精拟合中间圆；每个外环仍须验证当前像素，历史数据仅为种子。"""
    line_diagnostics = {}
    line = find_station_center(
        full_frame,
        fine=False,
        target=target,
        previous=line_previous,
        diagnostics=line_diagnostics,
        native_refine=False,
    )
    if diagnostics is not None:
        diagnostics.update(line_diagnostics)
    if line is None or line.get("kind", "center") != "center":
        if diagnostics is not None:
            diagnostics["rejected_at"] = "three_ring_confirmation"
        return None
    if diagnostics is not None:
        diagnostics["line_center"] = [float(line["u"]), float(line["v"])]
        diagnostics["line_circles"] = line.get("circles")
        diagnostics["line_angle_deg"] = float(line["line_angle_deg"])
    if full_frame.shape[:2] == (2464, 3264):
        sx, sy = 3264 / 636, 2464 / 480
        u = LEGACY_FINE_TARGET[0] + (line["u"] - target[0]) * sx
        v = LEGACY_FINE_TARGET[1] + (line["v"] - target[1]) * sy
    else:
        # 非CSI图像保留原有裁剪映射。
        sx, sy = fine_frame.shape[1] / 640, fine_frame.shape[0] / 480
        u, v = line["u"] * sx, line["v"] * sy
    if diagnostics is not None:
        diagnostics["native_seed"] = [float(u), float(v)]
    if not (0 <= u < fine_frame.shape[1] and 0 <= v < fine_frame.shape[0]):
        if diagnostics is not None:
            diagnostics["rejected_at"] = "outside_crop"
        return None
    # 保持精定位原采集窗口，不允许远处角落圆成为动作目标。

    if abs(u - LEGACY_FINE_TARGET[0]) > 300 or abs(v - LEGACY_FINE_TARGET[1]) > 300:
        if diagnostics is not None:
            diagnostics["rejected_at"] = "outside_fine_window"
        return None
    # 在局部重新确认圆，不把低分辨率圆心直接当原图种子；纹理和反光可能引入像素偏差。

    center = find_station_center(
        fine_frame, fine=True, previous=(u, v), local_only=True
    )
    if center is None:
        if diagnostics is not None:
            diagnostics["rejected_at"] = "native_middle_fit"
        return None
    if diagnostics is not None:
        diagnostics["native_center"] = [float(center["u"]), float(center["v"])]
    if math.hypot((center["u"] - u) / sx, (center["v"] - v) / sy) > 12:
        if diagnostics is not None:
            diagnostics["rejected_at"] = "middle_identity_mismatch"
        return None
    return dict(
        center,
        line_angle_deg=float(line["line_angle_deg"]),
        line_circles=line.get("circles"),
    )

