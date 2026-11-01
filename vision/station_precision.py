"""1080p 三圆像素定位，仅返回特征，不发送运动命令。

中央 1440×1080 区域缩成 640×480 作粗搜索，搜索结果只作为候选种子。
三圆中心最终都在原始分辨率图像中验证和细化，不沿用其他相机的标定。
"""

import math
import time

import cv2
import numpy as np

from station_ring import find_station_center, refine_ring_center


def _native_seed(frame, seed):
    """用原分辨率的完整同心轮廓修正粗搜索种子。

    霍夫圆和粗轮廓只是候选；要求多个不同半径的环近似同心后才更新种子。
    """
    x, y, r = seed
    left, top = max(0, int(x - 1.8 * r)), max(0, int(y - 1.8 * r))
    right, bottom = min(frame.shape[1], int(x + 1.8 * r) + 1), min(
        frame.shape[0], int(y + 1.8 * r) + 1
    )
    gray = cv2.cvtColor(frame[top:bottom, left:right], cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0.7)
    _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    fits = []
    adaptive = cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, 51, 8
    )
    contours = list(cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2])
    contours += list(
        cv2.findContours(adaptive, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2]
    )
    for contour in contours:
        if len(contour) < 50:
            continue
        (cx, cy), (w, h), angle = cv2.fitEllipse(contour)
        if min(w, h) <= 0 or min(w, h) / max(w, h) < 0.6:
            continue
        radius = math.sqrt(w * h) / 2
        if (
            not 0.45 * r < radius < 1.6 * r
            or math.hypot(cx + left - x, cy + top - y) > 0.5 * r
        ):
            continue
        p = contour[:, 0, :].astype(float) - (cx, cy)
        a = math.radians(angle)
        ex = (p[:, 0] * math.cos(a) + p[:, 1] * math.sin(a)) / (w / 2)
        ey = (-p[:, 0] * math.sin(a) + p[:, 1] * math.cos(a)) / (h / 2)
        sectors = (
            np.floor((np.arctan2(ey, ex) + math.pi) * 8 / math.pi).astype(int) % 16
        )
        residual = np.sqrt(np.mean((np.hypot(ex, ey) - 1) ** 2)) * radius
        if len(np.unique(sectors)) < 14 or residual > max(1.5, r * 0.012):
            continue
        fits.append((cx + left, cy + top, radius, len(contour)))
    clusters = []
    for candidate in fits:
        group = [
            p
            for p in fits
            if math.hypot(p[0] - candidate[0], p[1] - candidate[1]) < max(2, r * 0.025)
        ]
        if (
            len(group) >= 2
            and max(p[2] for p in group) - min(p[2] for p in group) > r * 0.12
        ):
            clusters.append(group)
    if not clusters:
        return None
    group = max(clusters, key=lambda g: sum(p[3] for p in g))
    center = np.average(np.array(group)[:, :2], axis=0, weights=[p[3] for p in group])
    return (float(center[0]), float(center[1]), r)


def locate(frame, previous=None):
    if frame is None or frame.shape[:2] != (1080, 1920):
        raise ValueError("station_precision requires native 1920x1080 BGR")
    started = time.perf_counter()
    view = cv2.resize(frame[:, 240:1680], (640, 480), interpolation=cv2.INTER_AREA)
    details = {}
    coarse = find_station_center(
        view, native_refine=False, previous=previous, diagnostics=details
    )
    if (
        coarse is None
        or coarse.get("kind", "center") != "center"
        or len(coarse["circles"]) != 3
    ):
        return None
    rows = []
    for x, y, radius in coarse["circles"]:
        seed = ((x + 0.5) * 2.25 - 0.5 + 240, (y + 0.5) * 2.25 - 0.5, radius * 2.25)
        seed = _native_seed(frame, seed)
        if seed is None:
            return None
        center, accepted = refine_ring_center(frame, seed)
        if not accepted:
            return None
        rows.append(center)
    rows.sort(key=lambda row: row[0])
    points = np.asarray([row[:2] for row in rows], dtype=np.float64)
    first, second = np.linalg.norm(np.diff(points, axis=0), axis=1)
    if not (270 <= first <= 630 and 270 <= second <= 630):
        return None
    if abs(first - second) > 0.15 * max(first, second):
        return None
    direction = points[2] - points[0]
    length = float(np.linalg.norm(direction))
    angle = math.degrees(math.atan2(direction[1], direction[0]))
    offset = points[1] - points[0]
    line_error = (
        abs(float(direction[0] * offset[1] - direction[1] * offset[0])) / length
    )
    if abs(angle) > 20 or line_error > 8:
        return None
    return dict(
        u=rows[1][0],
        v=rows[1][1],
        circles=[list(row) for row in rows],
        line_angle_deg=angle,
        middle_line_error_px=line_error,
        spacing_px=[float(first), float(second)],
        search_circles=coarse["circles"],
        coordinate_space="raw_native_1920x1080",
        calibrated_mm=False,
        detect_ms=(time.perf_counter() - started) * 1000,
    )


def overlay(frame, result):
    out = frame.copy()
    if result is None:
        cv2.putText(
            out,
            "NO VERIFIED TRIPLET",
            (30, 50),
            cv2.FONT_HERSHEY_SIMPLEX,
            1,
            (0, 0, 255),
            2,
        )
        return out
    for i, (x, y, r) in enumerate(result["circles"]):
        p = (round(x), round(y))
        cv2.circle(out, p, round(r), (0, 220, 0), 2)
        cv2.drawMarker(out, p, (0, 0, 255), cv2.MARKER_CROSS, 24, 2)
        cv2.putText(
            out,
            "%d: %.2f, %.2f" % (i + 1, x, y),
            (p[0] - 110, p[1] - round(r) - 15),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 0, 255),
            2,
        )
    cv2.line(
        out,
        tuple(round(v) for v in result["circles"][0][:2]),
        tuple(round(v) for v in result["circles"][2][:2]),
        (255, 160, 0),
        2,
    )
    cv2.putText(
        out,
        "RAW PIXELS | angle %.3f deg | %.1f ms"
        % (result["line_angle_deg"], result["detect_ms"]),
        (30, 45),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.9,
        (0, 0, 255),
        2,
    )
    return out


if __name__ == "__main__":
    import argparse
    import json
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    frame = cv2.imread(str(args.image))
    result = locate(frame)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "result.json").write_text(
        json.dumps(result, indent=2), encoding="utf8"
    )
    cv2.imwrite(str(args.output / "overlay.png"), overlay(frame, result))
    print(json.dumps(result))
    raise SystemExit(0 if result is not None else 2)
