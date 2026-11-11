"""破碎圆弧的同心暗线细化；只接收已由地面同心边缘验证的候选。"""
import cv2
import numpy as np


def _radial_score(values):
    """角向中位数抑制局部遮挡，仍要求三条间隔足够的印刷暗线。"""
    radial = np.median(values, axis=1)
    return _radial_profile_score(radial)


def _radial_profile_score(radial):
    contrast = (radial[:-6] + radial[6:]) / 2 - radial[3:-3]
    peaks = np.where((contrast[1:-1] > contrast[:-2]) &
                     (contrast[1:-1] >= contrast[2:]))[0] + 1
    selected = []
    for index in sorted(peaks, key=lambda i: contrast[i], reverse=True):
        if all(abs(index - other) >= 5 for other in selected):
            selected.append(index)
        if len(selected) == 3:
            break
    return sum(contrast[i] for i in selected) if len(selected) == 3 else 0.


def polar_center(frame, circle):
    u, v, radius = circle
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    angles = np.arange(80, dtype=np.float32) * 2 * np.pi / 80
    radii = np.arange(max(5, radius * .7), radius * 1.45, 1, dtype=np.float32)
    dx = np.cos(angles)[None, :] * radii[:, None]
    dy = np.sin(angles)[None, :] * radii[:, None]

    def scores(points):
        # 合并同批候选的重映射调用；限制批次大小以约束 Jetson 内存占用。
        result = []
        for start in range(0, len(points), 16):
            chunk = np.asarray(points[start:start + 16], dtype=np.float32)
            mx = (dx[None, :, :] + chunk[:, 0, None, None]).reshape(-1, 80)
            my = (dy[None, :, :] + chunk[:, 1, None, None]).reshape(-1, 80)
            values = cv2.remap(gray, mx, my, cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_REFLECT)
            values = values.reshape(len(chunk), len(radii), 80)
            # 先批量求中位数，避免采样图整块转 float64；评分精度不变。
            radial = np.median(values, axis=2)
            result.extend(_radial_profile_score(profile) for profile in radial)
        return result

    best = (0., u, v)
    for step, span in ((3, radius * .22), (1, 3), (.25, 1)):
        _, cx, cy = best
        points = [(float(x), float(y))
                  for x in np.arange(cx - span, cx + span + .01, step)
                  for y in np.arange(cy - span, cy + span + .01, step)]
        best = max((score, x, y) for (x, y), score in zip(points, scores(points)))

    # 在离散峰附近拟合连续二次曲面，减少 0.25 像素网格切换。
    # 仅接受严格局部极大、位于邻域内、且实测评分无明显下降的解。
    score, x, y = best
    offsets = [(a, b) for a in (-.25, 0., .25) for b in (-.25, 0., .25)]
    samples = scores([(x + a, y + b) for a, b in offsets])
    design = np.asarray([[a*a, a*b, b*b, a, b, 1.] for a, b in offsets])
    # 显式数值阈值兼容 Jetson NumPy 1.13，保持新版 rcond=None 的计算含义。
    cutoff = np.finfo(float).eps * max(design.shape)
    a, b, c, d, e, _ = np.linalg.lstsq(design, samples, rcond=cutoff)[0]
    hessian = np.array([[2*a, b], [b, 2*c]])
    if np.linalg.eigvalsh(hessian).max() < -1e-6:
        offset = np.linalg.solve(hessian, -np.array([d, e]))
        if np.max(np.abs(offset)) <= .25:
            candidate = (x + offset[0], y + offset[1])
            if scores([candidate])[0] >= score - .5:
                x, y = candidate
    return (float(x), float(y), radius), score > 30
