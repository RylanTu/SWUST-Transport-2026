"""按颜色引导搜索并保守细化亚像素圆心；裁剪与拟合都不改变校正工作图的坐标原点和高度映射。"""

import cv2
import numpy as np

_map_key = None
_maps = None


def red_outer_rims(frame, expected_radius, max_radius_ratio=1.38):
    """从红色连通域拟合完整外缘，排除内部反光、残缺轮廓和大小不符的侧壁。"""
    blue, green, red = cv2.split(frame)
    dominance = cv2.subtract(red, cv2.max(blue, green))
    mask = cv2.inRange(dominance, 21, 255) & cv2.inRange(red, 66, 255)
    return complete_color_rims(mask, expected_radius, max_radius_ratio)


def complete_color_rims(mask, expected_radius, max_radius_ratio):
    """颜色区域只提供完整外缘。拒绝碰到图像边界、明显椭圆或边缘残缺的候选。"""
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5,5),np.uint8))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]
    rows = []
    height,width = mask.shape
    for contour in contours:
        area = cv2.contourArea(contour)
        if len(contour) < 20 or area < np.pi*(.68*expected_radius)**2:
            continue
        x,y,w,h = cv2.boundingRect(contour)
        if x <= 0 or y <= 0 or x+w >= width or y+h >= height:
            continue
        (u,v),(a,b),angle = cv2.fitEllipse(contour)
        radius = (a+b)/4
        # 实拍完整外缘半径约为当前高度模型预测值的1.25–1.33倍。
        if not .80*expected_radius <= radius <= max_radius_ratio*expected_radius or min(a,b) < .82*max(a,b):
            continue
        ellipse_area = np.pi*a*b/4
        if not .88 <= area/ellipse_area <= 1.08:
            continue
        angle = np.radians(angle)
        dx,dy = (contour[:,0]-[u,v]).T
        radial = np.hypot(2*(dx*np.cos(angle)+dy*np.sin(angle))/a,
                          2*(dy*np.cos(angle)-dx*np.sin(angle))/b)
        if np.percentile(np.abs(radial-1),90) <= .09:
            rows.append(dict(u=u,v=v))
    return rows


def dark_blue_top_rims(frame, expected_radius):
    """高位深蓝顶面比侧壁有更强的蓝通道优势，按本帧强度分开两者。"""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    blue, green, red = cv2.split(frame)
    dominance = cv2.subtract(blue, cv2.max(green, red))
    blue_pixels = ((hsv[:, :, 0] >= 109) & (hsv[:, :, 0] <= 135)
                   & (hsv[:, :, 1] >= 80) & (dominance >= 15))
    values = dominance[blue_pixels]
    if values.size < 20:
        return []
    threshold, _ = cv2.threshold(values, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    for level in (threshold, threshold-4, threshold+4):
        mask = np.uint8(blue_pixels & (dominance > level))*255
        rims = complete_color_rims(mask, expected_radius, max_radius_ratio=1.90)
        if len(rims) == 1:
            return rims
    return []


def contour_edge_candidates(frame, expected_radius):
    """完整边缘轮廓拟合代替Hough投票，只产生候选，仍走原顶面验收。

    圆台颜色轮廓可能包含侧壁，因此拟合灰度边缘，不使用颜色区域质心。
    仅接收接近圆形、覆盖充分且残差小的轮廓；倾斜/缺边交回原检测器。
    """
    gray=cv2.GaussianBlur(cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY),(5,5),1)
    edges=cv2.Canny(gray,15,40)
    distance=cv2.distanceTransform(255-edges,cv2.DIST_L2,3)
    contours=cv2.findContours(edges,cv2.RETR_LIST,cv2.CHAIN_APPROX_NONE)[-2]
    seeds=[]
    for contour in contours:
        if len(contour)<40:continue
        (u,v),(a,b),_=cv2.fitEllipse(contour)
        if min(a,b)<=0 or min(a,b)/max(a,b)<.90:continue
        radius=(a+b)/4
        if abs(radius-expected_radius)>expected_radius*.15:continue
        xy=contour[:,0,:].astype(float)-[u,v]
        design = np.column_stack((2*xy, np.ones(len(xy))))
        # Jetson NumPy 1.13 不接受 rcond=None；显式复现新版默认的相对奇异值阈值。
        cutoff = np.finfo(float).eps * max(design.shape)
        fit = np.linalg.lstsq(design, (xy*xy).sum(axis=1), rcond=cutoff)[0]
        r2=fit[2]+fit[0]**2+fit[1]**2
        if r2<=0:continue
        r=np.sqrt(r2);delta=xy-fit[:2]
        error=np.sqrt(np.mean((np.linalg.norm(delta,axis=1)-r)**2))
        sectors=np.floor((np.arctan2(delta[:,1],delta[:,0])+np.pi)*16/(2*np.pi)).astype(int)%16
        if error>1 or len(np.unique(sectors))<14:continue
        center=np.array([u,v])+fit[:2]
        if not any(np.linalg.norm(center-np.array(s[:2]))<2 for s in seeds):
            seeds.append((center[0],center[1],r,0))
    return gray,np.array([seeds],np.float32) if seeds else None,[distance]


def contour_first_top(frame, expected_radius, **kwargs):
    """快速完整顶面成功即返回；否则使用原Hough/遮挡恢复，不放宽验收。"""
    from recognition import material_top_circles
    rows=material_top_circles(frame,expected_radius,candidate_mode='contour',**kwargs)
    if rows:
        return rows
    # 已知顶面尺寸先只搜索灰度强外缘；弱边缘/黑色仍回退原多通道算法。
    # 此路径不放宽最终颜色、半径或圆缘验收，不以颜色质心替代圆心。
    if expected_radius and str(kwargs.get('target_color')) != '5':
        options = dict(kwargs, fast_search=True)
        rows = material_top_circles(frame, expected_radius, candidate_mode='gray', **options)
        strong = [r for r in rows if r['support'] >= .9 and r['rim_contrast'] >= .2]
        if strong:
            # 只有全部候选都是强外缘或其内部反光时才提前结束；独立目标保留歧义。
            if all(r in strong or any(_inside_strong_rim(r, top) for top in strong) for r in rows):
                return strong
    return material_top_circles(frame,expected_radius,**kwargs)


def _inside_strong_rim(inner, outer):
    """同色强外缘附近较小的纹理/侧壁候选；独立物块保留。"""
    return (inner['color'] == outer['color'] and inner['r'] < outer['r'] and
            np.hypot(inner['u']-outer['u'], inner['v']-outer['v']) <= .75*outer['r'] and
            outer['support'] >= .9 and outer['rim_contrast'] >= .2 and
            inner['quality']+inner['rim_contrast'] < outer['quality']+outer['rim_contrast']-.2)



def material_color_mask(hsv, code, bands):
    """只适度放宽阴影和低饱和反光的亮度、饱和度下限，不扩大色相或黑色范围；与顶面验证共用掩膜，保存的样本和圆环阈值不变。"""
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in bands:
        lower = np.array(low, dtype=np.uint8)
        if str(code) != "5":
            lower[1] = max(min(int(low[1]), 20), round(int(low[1]) * 0.6))
            lower[2] = max(min(int(low[2]), 25), round(int(low[2]) * 0.65))
        upper = np.array(high, dtype=np.uint8)
        if str(code) == "5":
            # 灰黑像素色相无意义，不能被色相下限排除；保留用户饱和度和亮度限制。

            lower[0], upper[0] = 0, 180
            # 深色物料仍有明显饱和度，不能仅因亮度低就归入黑色。
            upper[1] = min(upper[1], 80)
        # 只修正旧的默认黄色阈值，自定义范围与色相不变。

        if (
            str(code) == "2"
            and tuple(low) == (20, 90, 90)
            and tuple(high) == (30, 150, 175)
        ):
            upper[1:] = 255
        mask |= cv2.inRange(hsv, lower, upper)
    return mask


def material_edge_candidates(frame, hsv, threshold, expected_radius=None, grayscale_only=False):
    """同时从灰度和HSV亮度搜索，蓝色弱灰度边缘用亮度补充；种子仍须通过颜色、半径、周边及顶面验证。"""
    gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (9, 9), 2)
    value = None if grayscale_only else cv2.GaussianBlur(hsv[:, :, 2], (9, 9), 2)
    # 粗平滑抑制纹理，但会把窄外缘与侧壁融合。保留一个较细灰度尺度，
    # 防止曝光改变后只剩反光小圆候选；三个通道仍共用完整顶面验收。
    fine_gray = None if grayscale_only else cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (5, 5), 1)
    # 快速候选与最终验证共用半径范围，弱边缘仍保留原全幅搜索兜底。

    minimum, maximum = 18, 65
    if expected_radius:
        minimum = max(18, int(np.ceil(expected_radius * 0.8)))
        maximum = min(65, int(np.floor(expected_radius * 1.2)))
    seeds = []
    distances = []
    channels = (gray,) if grayscale_only else (gray, value, fine_gray)
    for source, channel in enumerate(channels):
        found = cv2.HoughCircles(
            channel,
            cv2.HOUGH_GRADIENT,
            1,
            8,
            param1=25,
            param2=threshold,
            minRadius=minimum,
            maxRadius=maximum,
        )
        if found is not None:
            seeds.extend((u, v, r, source) for u, v, r in found[0])
        distances.append(
            cv2.distanceTransform(255 - cv2.Canny(channel, 5, 15), cv2.DIST_L2, 3)
        )
    circles = np.asarray([seeds], dtype=np.float32) if seeds else None
    return gray, circles, distances


def occluded_top_circles(
    frame, hsv, masks, expected_radius, existing, allow_black, target_color=None
):
    """遮挡时从露出的实测圆弧求圆心，不用偏向可见侧的颜色质心；要求分散圆弧和受限半径，黑色需至少150°，完全遮住不输出坐标。"""
    if not expected_radius:
        return []
    missing = set(masks) - {row["color"] for row in existing}
    if target_color is not None:
        allowed = (
            {str(c) for c in target_color}
            if isinstance(target_color, (tuple, list, set))
            else {str(target_color)}
        )
        missing.intersection_update(allowed)
    if not allow_black:
        missing.discard("5")
    if not missing:
        return []
    value = cv2.GaussianBlur(hsv[:, :, 2], (5, 5), 1)
    seeds = cv2.HoughCircles(
        value,
        cv2.HOUGH_GRADIENT,
        1,
        8,
        param1=25,
        param2=12,
        minRadius=round(expected_radius * 0.8),
        maxRadius=round(expected_radius * 1.2),
    )
    if seeds is None:
        return []
    edges = cv2.Canny(value, 15, 40)
    height, width = value.shape
    edge_y, edge_x = np.nonzero(edges)
    output = []
    for u, v, r in seeds[0]:
        if u - r < 0 or v - r < 0 or u + r >= width or v + r >= height:
            continue
        left, top = max(0, int(u - r)), max(0, int(v - r))
        right, bottom = min(width, int(u + r) + 2), min(height, int(v + r) + 2)
        yy, xx = np.ogrid[top:bottom, left:right]
        face = (xx - u) ** 2 + (yy - v) ** 2 < (0.8 * r) ** 2
        scores = {
            code: float(np.mean(mask[top:bottom, left:right][face] > 0))
            for code, mask in masks.items()
        }
        chromatic = {code: score for code, score in scores.items() if code != "5"}
        code = max(chromatic, key=chromatic.get)
        if scores[code] < 0.35 and allow_black:
            code = "5"
        if code not in missing or scores[code] < 0.4:
            continue
        if code != "5" and scores[code] / max(sum(chromatic.values()), 1e-6) < 0.8:
            continue
        if code == "5" and scores[code] > 0.85:
            continue
        if code == "5":
            exposed = hsv[top:bottom, left:right][face]
            occluder = exposed[exposed[:, 2] > 65]
            # 黑色顶面后的浅色夹爪是明确亮遮挡；稍亮地面或阴影不算遮挡。

            if (
                len(occluder) < 40
                or np.median(occluder[:, 2]) < 100
                or np.median(occluder[:, 1]) > 65
            ):
                continue
        # 拟合限定在种子邻域，远处侧壁不能把圆心拉到另一个圆。

        x, y = edge_x, edge_y
        distance = np.hypot(x - u, y - v)
        chosen = np.abs(distance - r) < 3.5
        x, y = x[chosen], y[chosen]
        angle = np.arctan2(y - v, x - u)
        ix = np.clip(np.round(u + 0.75 * r * np.cos(angle)).astype(int), 0, width - 1)
        iy = np.clip(np.round(v + 0.75 * r * np.sin(angle)).astype(int), 0, height - 1)
        ox = np.clip(np.round(u + 1.1 * r * np.cos(angle)).astype(int), 0, width - 1)
        oy = np.clip(np.round(v + 1.1 * r * np.sin(angle)).astype(int), 0, height - 1)
        contrast = value[iy, ix].astype(float) - value[oy, ox]
        visible = (masks[code][iy, ix] > 0) & (np.abs(contrast) > 8)
        if code != "5":
            visible &= contrast > 8
        else:
            visible &= contrast < -8
            pixels = hsv[top:bottom, left:right][
                face & (masks[code][top:bottom, left:right] > 0)
            ]
            if (
                np.median(pixels[:, 1]) > 40
                or np.percentile(pixels[:, 2], 80) - np.percentile(pixels[:, 2], 10)
                > 20
            ):
                continue
        x, y = x[visible].astype(float), y[visible].astype(float)
        if len(x) < 32:
            continue
        for _ in range(3):
            local_x, local_y = x - u, y - v
            fit = np.linalg.lstsq(
                np.column_stack((2 * local_x, 2 * local_y, np.ones(len(x)))),
                local_x**2 + local_y**2,
                rcond=1e-12,
            )[0]
            squared = fit[2] + fit[0] ** 2 + fit[1] ** 2
            if squared <= 0:
                break
            fu, fv, fr = u + fit[0], v + fit[1], np.sqrt(squared)
            residual = np.abs(np.hypot(x - fu, y - fv) - fr)
            keep = residual < 1.5
            if np.count_nonzero(keep) < 32:
                break
            x, y = x[keep], y[keep]
        else:
            sectors = (
                np.floor(
                    (np.arctan2(y - fv, x - fu) + np.pi) * 24 / (2 * np.pi)
                ).astype(int)
                % 24
            )
            support = len(np.unique(sectors)) / 24.0
            error = np.sqrt(np.mean((np.hypot(x - fu, y - fv) - fr) ** 2))
            if (
                support < (10 if code == "5" else 6) / 24.0
                or error > 1
                or np.hypot(fu - u, fv - v) > 6
                or abs(fr - expected_radius) > expected_radius * 0.2
                or abs(fr - r) > 4
            ):
                continue
            if support < 7 / 24.0 and (
                error > 0.65 or np.hypot(fu - u, fv - v) > 2 or abs(fr - r) > 2
            ):
                continue
            # 交错边缘子集须分别得到一致圆心，避免短圆弧虽残差小却外推出远处圆心。

            stable = True
            for offset in (0, 1):
                sx, sy = x[offset::2] - u, y[offset::2] - v
                check = np.linalg.lstsq(
                    np.column_stack((2 * sx, 2 * sy, np.ones(len(sx)))),
                    sx * sx + sy * sy,
                    rcond=1e-12,
                )[0]
                if np.hypot(u + check[0] - fu, v + check[1] - fv) > 1.5:
                    stable = False
            if not stable:
                continue
            # 黑色必须有低饱和暗顶面，不接受单纯暗斑或地面文字。

            if code == "5" and (
                np.median(hsv[iy[visible], ix[visible], 1]) > 65
                or np.median(hsv[iy[visible], ix[visible], 2]) > 65
            ):
                continue
            output.append(
                dict(
                    u=float(fu),
                    v=float(fv),
                    r=float(fr),
                    color=code,
                    coverage=scores[code],
                    support=support,
                    quality=float(
                        support - 2 * abs(fr - expected_radius) / expected_radius
                    ),
                    black_geometry=code == "5",
                    partial=True,
                    arc_fit_error=float(error),
                )
            )
    selected = []
    for row in sorted(output, key=lambda item: item["quality"], reverse=True):
        if not any(
            row["color"] == other["color"]
            and np.hypot(row["u"] - other["u"], row["v"] - other["v"]) < expected_radius
            for other in selected
        ):
            selected.append(row)
    return selected


def undistort_maps(matrix, distortion):
    global _map_key, _maps
    key = (matrix.shape, matrix.tobytes(), distortion.shape, distortion.tobytes())
    if key != _map_key:
        _maps = cv2.initUndistortRectifyMap(
            matrix, distortion, None, matrix, (640, 480), cv2.CV_16SC2
        )
        _map_key = key
    return _maps


def refine_centers(frame, rows):
    """拟合完整近邻圆边缘；歧义或残缺边缘保留原圆检测结果。"""
    output = []
    height, width = frame.shape[:2]
    for original in rows:
        row = dict(original)
        u, v, radius = (float(row[name]) for name in ("u", "v", "r"))
        margin = int(np.ceil(radius + 7))
        left, top = max(0, int(u) - margin), max(0, int(v) - margin)
        right, bottom = min(width, int(u) + margin + 1), min(
            height, int(v) + margin + 1
        )
        gray = cv2.cvtColor(frame[top:bottom, left:right], cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 1)
        ys, xs = np.nonzero(cv2.Canny(gray, 15, 40))
        x, y = xs.astype(float) + left - u, ys.astype(float) + top - v
        chosen = np.abs(np.hypot(x, y) - radius) < 3.5
        x, y = x[chosen], y[chosen]
        if len(x) < 40:
            output.append(row)
            continue
        # 要求覆盖12个角向扇区，避免只拟合短侧壁圆弧。
        sectors = (
            np.floor((np.arctan2(y, x) + np.pi) * 16 / (2 * np.pi)).astype(int) % 16
        )
        if len(np.unique(sectors)) < 12:
            output.append(row)
            continue
        fit = None
        for _ in range(2):
            fit = np.linalg.lstsq(
                np.column_stack((2 * x, 2 * y, np.ones(len(x)))),
                x * x + y * y,
                rcond=1e-12,
            )[0]
            squared = fit[2] + fit[0] ** 2 + fit[1] ** 2
            if squared <= 0:
                fit = None
                break
            fitted_radius = np.sqrt(squared)
            residual = np.abs(np.hypot(x - fit[0], y - fit[1]) - fitted_radius)
            keep = residual < 1.5
            if np.count_nonzero(keep) < 40:
                fit = None
                break
            x, y = x[keep], y[keep]
        if fit is not None:
            sectors = (
                np.floor(
                    (np.arctan2(y - fit[1], x - fit[0]) + np.pi) * 16 / (2 * np.pi)
                ).astype(int)
                % 16
            )
            if (
                len(np.unique(sectors)) >= 12
                and np.hypot(fit[0], fit[1]) <= 2
                and abs(fitted_radius - radius) <= 2.5
                and np.sqrt(
                    np.mean((np.hypot(x - fit[0], y - fit[1]) - fitted_radius) ** 2)
                )
                <= 1
            ):
                # 保持已验证半径，只细化圆心。
                row["u"], row["v"] = u + float(fit[0]), v + float(fit[1])
                row["refined"] = True
        output.append(row)
    return output


def target_circles(
    frame,
    color,
    detector,
    mask_fn,
    expected_radius=None,
    previous=None,
    force_full=False,
):
    """先搜索颜色连通域，定期恢复全图；局部坐标先转回全幅再确认与映射，验证规则不变。"""
    height, width = frame.shape[:2]
    boxes = []
    if force_full:
        boxes = [(0, 0, width, height)]
    elif previous is not None:
        u, v = previous
        boxes = [
            (
                max(0, int(u) - 100),
                max(0, int(v) - 100),
                min(width, int(u) + 101),
                min(height, int(v) + 101),
            )
        ]
    else:
        mask = mask_fn(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), color, "material")
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[
            -2
        ]
        for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:8]:
            if cv2.contourArea(contour) < 80:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            box = (
                max(0, x - 70),
                max(0, y - 70),
                min(width, x + w + 70),
                min(height, y + h + 70),
            )
            # 合并相交的扩展区域，避免重复圆检测。
            index = 0
            while index < len(boxes):
                other = boxes[index]
                if (
                    box[0] < other[2]
                    and other[0] < box[2]
                    and box[1] < other[3]
                    and other[1] < box[3]
                ):
                    box = (
                        min(box[0], other[0]),
                        min(box[1], other[1]),
                        max(box[2], other[2]),
                        max(box[3], other[3]),
                    )
                    boxes.pop(index)
                    index = 0
                else:
                    index += 1
            boxes.append(box)
    rows = []
    for left, top, right, bottom in boxes:
        for result in detector(
            frame[top:bottom, left:right],
            expected_radius,
            allow_black=str(color) == "5",
            hough_param2=15,
            target_color=str(color),
        ):
            if str(result["color"]) == str(color):
                row = dict(result)
                row["u"], row["v"] = row["u"] + left, row["v"] + top
                rows.append(row)
    return rows


def recover_black_top(frame, hsv, expected_radius, circles, edge_channels):
    # 普通通道恢复成功时保持原圆心。
    rows = _recover_black_channels(
        frame, hsv, expected_radius, circles, edge_channels, False
    )
    if rows:
        return rows
    return _recover_black_channels(
        frame, hsv, expected_radius, circles, edge_channels, True
    )


def _recover_black_channels(
    frame, hsv, expected_radius, circles, edge_channels, enhance
):
    """正常黑色失败后才在已验证暗物块内部恢复弱顶面；蓝绿通道须独立得到同一完整圆，单纯阴影不足以通过。"""
    if not expected_radius:
        return []
    theta = np.arange(72) * 2 * np.pi / 72
    bodies = []
    output = []
    for bu, bv, br, source in circles:
        if not 1.2 * expected_radius <= br <= 1.6 * expected_radius:
            continue
        xs = np.round(bu + br * np.cos(theta)).astype(int)
        ys = np.round(bv + br * np.sin(theta)).astype(int)
        if np.any((xs < 0) | (xs >= hsv.shape[1]) | (ys < 0) | (ys >= hsv.shape[0])):
            continue
        support = float(np.mean(edge_channels[int(source)][ys, xs] < 2.5))
        if support < 0.9 or not black_top_is_valid(
            hsv, float(bu), float(bv), float(br), support
        ):
            continue
        if any(np.hypot(bu - u, bv - v) < 5 for u, v in bodies):
            continue
        bodies.append((bu, bv))
        left, top = max(0, int(bu - br) - 3), max(0, int(bv - br) - 3)
        right, bottom = min(frame.shape[1], int(bu + br) + 4), min(
            frame.shape[0], int(bv + br) + 4
        )
        measured = []
        for channel in (0, 1):
            plane = cv2.GaussianBlur(frame[top:bottom, left:right, channel], (5, 5), 1)
            # 仅增强局部弱梯度；颜色和亮度验证仍用原图，平坦通道不会变出边缘。

            if enhance:
                plane = np.clip(
                    (plane.astype(np.float32) - float(np.median(plane))) * 2 + 100,
                    0,
                    255,
                ).astype(np.uint8)
            seeds = cv2.HoughCircles(
                plane,
                cv2.HOUGH_GRADIENT,
                1,
                1 if enhance else 8,
                param1=12,
                param2=10 if enhance else 15,
                minRadius=int(np.ceil(expected_radius * 0.9)),
                maxRadius=int(np.floor(expected_radius * 1.1)),
            )
            edges = cv2.distanceTransform(255 - cv2.Canny(plane, 5, 15), cv2.DIST_L2, 3)
            candidates = []
            for u, v, r in ([] if seeds is None else seeds[0]):
                if np.hypot(u + left - bu, v + top - bv) > br - r + 2:
                    continue
                xs = np.round(u + r * np.cos(theta)).astype(int)
                ys = np.round(v + r * np.sin(theta)).astype(int)
                if np.any(
                    (xs < 0)
                    | (xs >= plane.shape[1])
                    | (ys < 0)
                    | (ys >= plane.shape[0])
                ):
                    continue
                edge_support = float(np.mean(edges[ys, xs] < 2.5))
                if edge_support >= 0.85:
                    candidates.append(
                        (float(u + left), float(v + top), float(r), edge_support)
                    )
            measured.append(candidates)
        for u, v, r, support in measured[0]:
            for gu, gv, gr, gs in measured[1]:
                if np.hypot(u - gu, v - gv) > 2.5 or abs(r - gr) > 2:
                    continue
                cu, cv = (u + gu) / 2, (v + gv) / 2
                radius = (r + gr) / 2
                yy, xx = np.ogrid[top:bottom, left:right]
                face = (xx - cu) ** 2 + (yy - cv) ** 2 < (0.72 * radius) ** 2
                pixels = hsv[top:bottom, left:right][face]
                if (
                    len(pixels) < 40
                    or not 25 <= np.median(pixels[:, 2]) <= 65
                    or np.median(pixels[:, 1]) > 60
                    or np.percentile(pixels[:, 2], 80) - np.percentile(pixels[:, 2], 10)
                    > 12
                    or np.mean(pixels[:, 2] <= 65) < 0.95
                    or np.percentile(pixels[:, 1], 90) > 110
                ):
                    continue
                quality = (
                    min(support, gs)
                    - 2 * abs(radius - expected_radius) / expected_radius
                )
                output.append(
                    dict(
                        u=cu,
                        v=cv,
                        r=radius,
                        color="5",
                        coverage=0.9,
                        support=min(support, gs),
                        quality=quality,
                        black_geometry=True,
                        black_channel_recovery=True,
                    )
                )
    return sorted(output, key=lambda row: row["quality"], reverse=True)[:1]


def black_weak_top_is_valid(hsv, u, v, radius, support, circles, edge_channels):
    """只在较大已验证暗物块包围下恢复暗顶面；边沿仅作证据，绝不把边沿圆心作为抓取坐标。"""
    if support < 0.72:
        return False
    span = int(np.ceil(0.72 * radius)) + 1
    left, top = max(0, int(u) - span), max(0, int(v) - span)
    right, bottom = min(hsv.shape[1], int(u) + span + 1), min(
        hsv.shape[0], int(v) + span + 1
    )
    yy, xx = np.ogrid[top:bottom, left:right]
    pixels = hsv[top:bottom, left:right][
        (xx - u) ** 2 + (yy - v) ** 2 < (0.72 * radius) ** 2
    ]
    if (
        len(pixels) < 40
        or not 25 <= np.median(pixels[:, 2]) <= 65
        or np.median(pixels[:, 1]) > 60
        or np.percentile(pixels[:, 2], 80) - np.percentile(pixels[:, 2], 10) > 12
        or np.mean((pixels[:, 1] <= 80) & (pixels[:, 2] <= 65)) < 0.85
    ):
        return False
    theta = np.arange(72) * 2 * np.pi / 72
    levels = []
    for scale in (0.72, 1.16):
        x = u + radius * scale * np.cos(theta)
        y = v + radius * scale * np.sin(theta)
        if np.any(
            (x < 0) | (x >= hsv.shape[1] - 1) | (y < 0) | (y >= hsv.shape[0] - 1)
        ):
            return False
        levels.append(
            cv2.remap(
                hsv[:, :, 2],
                x[None, :].astype(np.float32),
                y[None, :].astype(np.float32),
                cv2.INTER_LINEAR,
            )
            .ravel()
            .astype(float)
        )
    contrast = levels[0] - levels[1]
    # 低曝光也降低边界对比，阈值保留下限并继续验证角向覆盖及物块外沿。

    contrast_min = float(np.clip(np.median(pixels[:, 2]) * 0.15, 6, 8))
    if (
        np.mean(contrast >= contrast_min) < 0.30
        or np.mean(contrast <= -contrast_min) < 0.30
        or np.mean(np.abs(contrast) >= contrast_min) < 0.78
    ):
        return False
    for bu, bv, br, source in circles:
        if not 1.2 * radius <= br <= 1.6 * radius:
            continue
        if np.hypot(bu - u, bv - v) > br - radius + 0.15 * radius:
            continue
        xs = np.round(bu + br * np.cos(theta)).astype(int)
        ys = np.round(bv + br * np.sin(theta)).astype(int)
        if np.any((xs < 0) | (xs >= hsv.shape[1]) | (ys < 0) | (ys >= hsv.shape[0])):
            continue
        body_support = float(np.mean(edge_channels[int(source)][ys, xs] < 2.5))
        if body_support >= 0.9 and black_top_is_valid(
            hsv, float(bu), float(bv), float(br), body_support
        ):
            return True
    return False


def black_top_is_valid(hsv, u, v, radius, support):
    """验证中性均匀圆面和亮度边界；允许反光灰顶面，但文字及地面圆环内部不能通过。"""
    if support < 0.72:
        return False
    span = int(np.ceil(radius * 1.6))
    left, top = max(0, int(u) - span), max(0, int(v) - span)
    right, bottom = min(hsv.shape[1], int(u) + span + 1), min(
        hsv.shape[0], int(v) + span + 1
    )
    patch = hsv[top:bottom, left:right]
    yy, xx = np.ogrid[top:bottom, left:right]
    face = (xx - u) ** 2 + (yy - v) ** 2 < (0.72 * radius) ** 2
    pixels = patch[face]
    if (
        len(pixels) < 40
        or np.mean(
            (pixels[:, 1] <= 80) & (pixels[:, 2] <= 130)
        )
        < 0.85
    ):
        return False
    spread = float(np.percentile(pixels[:, 2], 80) - np.percentile(pixels[:, 2], 10))
    theta = np.arange(72) * 2 * np.pi / 72
    levels = []
    for scale in (0.72, 1.16):
        x = u + radius * scale * np.cos(theta)
        y = v + radius * scale * np.sin(theta)
        if np.any(
            (x < 0) | (x >= hsv.shape[1] - 1) | (y < 0) | (y >= hsv.shape[0] - 1)
        ):
            return False
        levels.append(
            cv2.remap(
                hsv[:, :, 2],
                x[None, :].astype(np.float32),
                y[None, :].astype(np.float32),
                cv2.INTER_LINEAR,
            )
            .ravel()
            .astype(float)
        )
    contrast = levels[0] - levels[1]
    # 灰反光顶面须保留暗物块边沿；亮涂层包围的灰地面不是黑色物块。

    # 反光纹理可有两种边缘极性，只对高覆盖、中性且反光受限的候选使用绝对对比度。

    if spread > 20:
        brightness = float(np.median(pixels[:, 2]))
        # 场馆照明可能使黑色亮度超过70；亮顶面仍须有暗物块边沿，不能只是亮涂层中的灰斑。

        return (
            spread <= 50
            and support >= 0.85
            and 25 <= brightness <= 110
            and np.median(pixels[:, 1]) <= 40
            and (brightness <= 70 or np.mean(contrast >= 8) >= 0.45)
            and np.mean(np.abs(contrast) >= 8) >= 0.78
        )
    # 暗顶面两侧可能分别邻接亮地面和暗侧壁；要求整圆支持、中性顶面和两种极性，拒绝单条阴影边界。

    if (
        support >= 0.85
        and 25 <= np.median(pixels[:, 2]) <= 65
        and np.median(pixels[:, 1]) <= 60
        and spread <= 12
        and np.mean(contrast >= 8) >= 0.45
        and np.mean(contrast <= -8) >= 0.15
        and np.mean(np.abs(contrast) >= 8) >= 0.72
    ):
        return True
    if np.median(pixels[:, 2]) > 65:
        return np.mean(contrast >= 8) >= 0.72
    return np.mean(contrast <= -8) >= 0.72
