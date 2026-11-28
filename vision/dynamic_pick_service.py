"""动态抓取在线入口：新鲜画面→曝光姿态→基座目标→有限时域截获。

与dynamic_grasp中的离线规划器共用目标跟踪和投影数学。在线动作所有权在STM32：
Jetson只提出三轴目标/截获请求；STM32验收报文、限位和反馈并完成闭爪、抬升、存料。
不假定转盘匀速，不将PWM角当实测角；未完成运动相机标定时回复中止。
"""

import json
import math
import os
import struct
import threading
import time
import traceback
from collections import deque
from functools import partial
from pathlib import Path
import cv2
import numpy as np
from dynamic_parallel_descent import descent_clear
from dynamic_close_tracking import associate_closing_target
from arm_pose_history import ArmPoseHistory
from dynamic_grasp import Limits, Tracker, CircularTracker, pixel_to_base
from dynamic_capture_lane import (
    CaptureLane,
    closure_path_clear,
    rolling_closure_path_clear,
)


# 与固件 DYNAMIC_GRASP_COMMAND_MS 同步；按收包计时，不按推理结束续期。
COMMAND_GAP_SECONDS = 0.6


def packet(session, sequence, action, pose=(0, 0, 0), age_ms=0, close_ms=0):
    """与C端15字节载荷一致，位置0.1mm、角度0.1°；超界拒绝，不能截断溢出。"""
    values = [int(round(float(v) * 10)) for v in pose]
    body = struct.pack(
        '<HHBhhhHH',
        session,
        sequence,
        action,
        *values,
        max(0, int(math.ceil(age_ms))),
        int(round(close_ms)),
    )
    checksum = ord('D')
    for value in body:
        checksum ^= value
    return b'\xffD' + body + bytes([checksum, 254])


class Geometry:
    """基座Z向上，升降指令向下。tool原点为夹持中心，X为前推方向。

    base_radius_mm包含前移25mm后的旋转中心至推杆零位夹持中心距离。
    tool_from_camera必须为当前装配实测手眼变换，不能沿用固定机位单应矩阵。
    """

    def __init__(self, config):
        self.c = config
        self.k = np.asarray(config['camera_matrix'], float)
        self.distortion = np.asarray(config['distortion'], float)
        self.tc = np.asarray(config['tool_from_camera'], float)
        self._undistort_maps = None
        self._undistort_size = None
        self._scaled_maps = None
        self._scaled_key = None
        if self.k.shape != (3, 3) or self.tc.shape != (4, 4):
            raise ValueError('DYNAMIC MATRIX')
        if not all(np.isfinite(v).all() for v in (self.k, self.distortion, self.tc)):
            raise ValueError('DYNAMIC FINITE')
        r = self.tc[:3, :3]
        if (
            not np.allclose(r.T.dot(r), np.eye(3), atol=1e-5)
            or np.linalg.det(r) < 0.999
        ):
            raise ValueError('DYNAMIC ROTATION')
        if (
            not np.allclose(self.tc[3], [0, 0, 0, 1])
            or self.k[0, 0] <= 0
            or self.k[1, 1] <= 0
        ):
            raise ValueError('DYNAMIC MATRIX')
        if config['yaw_sign'] not in (-1, 1):
            raise ValueError('DYNAMIC YAW SIGN')
        # 旧配置默认单位倍率；新实车配置显式复用固件的实测前推倍率。
        self.push_scale = float(config.get('push_scale', 1.0))
        if not math.isfinite(self.push_scale) or self.push_scale <= 0:
            raise ValueError('DYNAMIC PUSH SCALE')

    def tool(self, pose):
        push, lift, yaw = pose
        angle = math.radians((yaw - self.c['yaw_zero_deg']) * self.c['yaw_sign'])
        co, si = math.cos(angle), math.sin(angle)
        radius = self.c['base_radius_mm'] + push * self.push_scale
        return np.array(
            [
                [co, -si, 0, radius * co],
                [si, co, 0, radius * si],
                [0, 0, 1, self.c['home_grip_z_mm'] - lift],
                [0, 0, 0, 1.0],
            ]
        )

    def undistort(self, frame):
        """镜头内参不随机构移动；缓存映射，避免每帧重新生成全图映射。"""
        size = (frame.shape[1], frame.shape[0])
        if self._undistort_size != size:
            self._undistort_maps = cv2.initUndistortRectifyMap(
                self.k, self.distortion, None, self.k, size, cv2.CV_16SC2
            )
            self._undistort_size = size
        return cv2.remap(frame, *self._undistort_maps, interpolation=cv2.INTER_LINEAR)

    def undistort_scaled(self, frame, scale):
        """直接生成检测尺寸的去畸变图，避免逐帧处理整张1280×960。

        按OpenCV像素中心约定变换内参；检测坐标须用相同半像素变换还原。
        仅缓存最近一个尺寸，避免随升降比例变化积累整套映射。
        """
        size = (int(round(frame.shape[1] * scale)), int(round(frame.shape[0] * scale)))
        key = (frame.shape[:2], float(scale), size)
        if self._scaled_key != key:
            matrix = self.k.copy()
            matrix[:2, :] *= scale
            matrix[0, 2] += (scale - 1) * 0.5
            matrix[1, 2] += (scale - 1) * 0.5
            self._scaled_maps = cv2.initUndistortRectifyMap(
                self.k, self.distortion, None, matrix, size, cv2.CV_16SC2
            )
            self._scaled_key = key
        return cv2.remap(frame, *self._scaled_maps, interpolation=cv2.INTER_LINEAR)

    def camera(self, pose):
        return self.tool(pose).dot(self.tc)

    def plane_point(self, uv, pose, z):
        return pixel_to_base(uv, self.k, self.camera(pose), z)

    def inverse(self, xy, z, near_yaw):
        angle = (
            math.degrees(math.atan2(xy[1], xy[0])) / self.c['yaw_sign']
            + self.c['yaw_zero_deg']
        )
        angle += round((near_yaw - angle) / 360) * 360
        return np.array(
            [
                (np.linalg.norm(xy) - self.c['base_radius_mm']) / self.push_scale,
                self.c['home_grip_z_mm'] - z,
                angle,
            ]
        )

    def project(self, point, pose):
        p = np.linalg.inv(self.camera(pose)).dot(np.r_[point, 1])[:3]
        if p[2] <= 0:
            raise ValueError('TARGET BEHIND CAMERA')
        uv = self.k.dot(p)
        return uv[:2] / uv[2]

    def corridor(self, start, end):
        # 这是实测无碰撞关节盒，不把“末端可达”误当作整条扫掠路径安全。
        # 凸盒内插值始终在盒内；整个盒需覆盖夹爪、相机及物块外形进行机械验证。
        bounds = np.asarray(self.c['validated_joint_box'], float)
        return bounds.shape == (3, 2) and all(
            np.isfinite(q).all()
            and np.all(q >= bounds[:, 0])
            and np.all(q <= bounds[:, 1])
            for q in (np.asarray(start), np.asarray(end))
        )


class LatestFrame:
    """唯一读帧线程，持续排空驱动缓存，保留最近8帧供曝光姿态配对。

    read结束时间减去实测曝光至read延迟，仍是估计曝光时间；延迟误差要纳入
    标定的误差预算。自动曝光下延迟变化必须在标定报告允许范围内。
    """

    def __init__(self, capture, lag):
        self.capture, self.lag = capture, lag
        self.lock = threading.Lock()
        self.stopped = threading.Event()
        self.value = None
        self.frames = deque(maxlen=8)
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while not self.stopped.is_set():
            ok, frame = self.capture.read()
            stamp = time.monotonic() - self.lag
            if not ok or frame is None:
                self.stopped.wait(0.01)
                continue
            with self.lock:
                self.value = (stamp, frame)
                self.frames.append(self.value)

    def snapshot(self, before=None):
        with self.lock:
            if before is None:
                return self.value
            # 最新图可能晚于最新反馈；选最近一张已有姿态包围的图，不外推姿态。
            return next(
                (row for row in reversed(self.frames) if row[0] <= before), None
            )

    def close(self):
        self.stopped.set()
        self.thread.join(timeout=1)
        # 读帧线程卡在驱动中时，调用方不能把同一个相机交给另一个识别线程。
        if self.thread.is_alive():
            raise RuntimeError('DYNAMIC CAMERA READ BLOCKED')


def reflective_black_centers(image):
    """在半径归一化为 36 px 的搜索区内验证反光黑块的完整暗边缘。"""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    saturation = hsv[:, :, 1]
    value = hsv[:, :, 2]
    circles = cv2.HoughCircles(
        cv2.GaussianBlur(value, (5, 5), 0),
        cv2.HOUGH_GRADIENT,
        1,
        20,
        param1=65,
        param2=21,
        minRadius=27,
        maxRadius=47,
    )
    if circles is None:
        return []

    angles = np.arange(72) * (2 * np.pi / 72)
    unit_circle = np.array([np.cos(angles), np.sin(angles)], dtype=np.float32)
    sample_radii = np.array([0.72, 0.94, 1.18], dtype=np.float32)
    offsets = unit_circle[:, None, :] * sample_radii[None, :, None]
    centers = []
    for u, v, radius in circles[0]:
        center = np.array([u, v], dtype=np.float32)
        x, y = center[:, None, None] + radius * offsets
        if (
            x.min() < 0
            or y.min() < 0
            or x.max() >= image.shape[1] - 1
            or y.max() >= image.shape[0] - 1
        ):
            continue
        inner, rim, outside = cv2.remap(value, x, y, cv2.INTER_LINEAR).astype(float)
        inner_saturation = cv2.remap(saturation, x[:1], y[:1], cv2.INTER_LINEAR)
        # 空盘印刷圆的轮廓虽暗，内部与外部的亮度接近。
        if (
            np.median(inner_saturation) <= 105
            and np.median(inner) <= 110
            and np.mean(outside - inner >= 18) >= 0.75
            and np.mean(outside - rim >= 20) >= 0.85
        ):
            centers.append(center)
    return centers


def detect(
    frame, geometry, pose, material, predicted=None, prepared=None, stop_window=None
):
    """按实际投影尺寸归一化至36px再调用现有圆检测；恢复全幅坐标后再投影。
    大尺寸近景不会被旧算法的65px半径上限丢掉。完整圆验证失败则保持，不猜中心。
    """
    from recognition import material_top_circles, color_mask
    from material_circle_fast import (
        target_circles,
        contour_first_top,
        red_outer_rims,
        complete_color_rims,
        dark_blue_top_rims,
    )

    height, width = frame.shape[:2]
    if [width, height] != geometry.c['image_size']:
        raise ValueError('DYNAMIC IMAGE SIZE')
    if geometry.c.get('plane_rectified', False):
        # 顶面是已知高度的平面：先消除透视再检测圆，避免将斜视椭圆硬当圆。
        # 该路径需要可靠手眼/高度，保留显式配置，不默认套用到实车。
        corners = np.array(
            [[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]],
            np.float32,
        )
        world = np.array(
            [geometry.plane_point(p, pose, material['top_z_mm'])[:2] for p in corners]
        )
        lo = world.min(axis=0)
        hi = world.max(axis=0)
        if predicted is not None:
            lo = np.maximum(lo, np.asarray(predicted) - 60)
            hi = np.minimum(hi, np.asarray(predicted) + 60)
        scale = 36 / material['top_radius_mm']
        size = np.ceil((hi - lo) * scale).astype(int)
        if np.any(size <= 0) or np.any(size > 2048):
            return []
        transform = cv2.getPerspectiveTransform(
            corners, ((world - lo) * scale).astype(np.float32)
        )
        flat = cv2.warpPerspective(
            (geometry.undistort(frame) if prepared is None else prepared),
            transform,
            tuple(size),
            borderValue=(180, 180, 180),
        )
        detector = (
            contour_first_top
            if geometry.c.get('contour_first', False)
            else material_top_circles
        )
        previous = None if predicted is None else (np.asarray(predicted) - lo) * scale
        rows = target_circles(
            flat, material['color'], detector, color_mask, 36, previous=previous
        )
        if not rows and previous is not None:
            rows = target_circles(flat, material['color'], detector, color_mask, 36)
        return [np.array([r['u'], r['v']]) / scale + lo for r in rows]
    center = predicted
    if center is None:
        center = geometry.plane_point(
            (width / 2, height / 2), pose, material['top_z_mm']
        )[:2]
    center3 = np.r_[center, material['top_z_mm']]
    uv = geometry.project(center3, pose)
    # 使用两个正交直径的平均投影估计尺度，歪相机也先经手眼映射。
    radius = material['top_radius_mm']
    projected = [
        np.linalg.norm(geometry.project(center3 + delta, pose) - uv)
        for delta in ([radius, 0, 0], [0, radius, 0])
    ]
    projected_radius = max(1.0, sum(projected) / 2)
    if stop_window is not None and str(material['color']) == '1':
        # 用原图完整红色外缘。先缩到36px会让内侧反光与真实轮廓粘连。
        # 低位实拍半径已经达到预测值的1.40倍，继续下降后仍须沿用完整外缘。
        max_radius_ratio = 1.65 if pose[1] >= 12.0 else 1.38
        rims = red_outer_rims(frame, projected_radius, max_radius_ratio)
        if rims:
            pixels = np.array([[[r['u'], r['v']]] for r in rims], dtype=float)
            corrected = cv2.undistortPoints(
                pixels, geometry.k, geometry.distortion, P=geometry.k
            )
            points = [
                geometry.plane_point(pixel[0], pose, material['top_z_mm'])[:2]
                for pixel in corrected
            ]
            points = [
                p
                for p in points
                if np.linalg.norm(p - stop_window[0]) <= stop_window[1]
            ]
            if points:
                return points
    scale = 36 / projected_radius
    if not 0.15 <= scale <= 3:
        return []
    if prepared is None:
        image = geometry.undistort_scaled(frame, scale)
    else:
        image = cv2.resize(
            prepared,
            None,
            fx=scale,
            fy=scale,
            interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR,
        )
    origin = np.zeros(2)
    if stop_window is not None:
        # 给允许区域内的整个顶面留出余量；坐标仍按完整标定画面反解。
        extent = stop_window[1] + 1.15 * radius + 4
        window_center3 = np.r_[stop_window[0], material['top_z_mm']]
        try:
            corners = np.array(
                [
                    geometry.project(window_center3 + [x, y, 0], pose)
                    for x in (-extent, extent)
                    for y in (-extent, extent)
                ]
            )
        except ValueError:
            # 近处俯拍可能只看见盘的一部分，外接矩形有角点越过相机平面。
            corners = None
        if corners is not None:
            corners = (corners + 0.5) * scale - 0.5
            left, top = np.maximum(0, np.floor(corners.min(axis=0))).astype(int)
            right, bottom = np.minimum(
                image.shape[1::-1], np.ceil(corners.max(axis=0)) + 1
            ).astype(int)
            if right - left < 20 or bottom - top < 20:
                return []
            image = image[top:bottom, left:right]
            origin = np.array([left, top])
    detector = (
        contour_first_top
        if geometry.c.get('contour_first', False)
        else material_top_circles
    )
    if stop_window is not None:
        # Hough直接搜索最终允许的半径范围，避免先投票无效尺寸再过滤。
        detector = partial(detector, fast_search=True)
    previous = (uv + 0.5) * scale - 0.5 - origin if predicted is not None else None
    rows = []
    if stop_window is not None and str(material['color']) == '2':
        # 实拍边角黄色顶面的归一化半径约46px，原36px搜索会漏外缘或误选侧壁。
        # 额外尺寸只接受完整强外缘；颜色与后续盘面坐标校验照常执行。
        outer_detector = partial(
            material_top_circles, candidate_mode='contour', fast_search=True
        )
        rows = [
            row
            for row in target_circles(
                image, '2', outer_detector, color_mask, 44, previous=previous
            )
            if row['support'] >= 0.9 and row['rim_contrast'] >= 0.2
        ]
    if not rows:
        rows = target_circles(
            image, material['color'], detector, color_mask, 36, previous=previous
        )
    if not rows and predicted is not None:
        # 局部跟踪失败才重新搜索目标颜色连通域，不直接放宽圆心验收。
        rows = target_circles(image, material['color'], detector, color_mask, 36)
    points = []
    for row in rows:
        pixel = (np.array([row['u'], row['v']]) + origin + 0.5) / scale - 0.5
        point = geometry.plane_point(pixel, pose, material['top_z_mm'])[:2]
        if (
            stop_window is None
            or np.linalg.norm(point - stop_window[0]) <= stop_window[1]
        ):
            points.append(point)
    if not points and stop_window is not None and str(material['color']) == '5':
        for center in reflective_black_centers(image):
            pixel = (center + origin + 0.5) / scale - 0.5
            point = geometry.plane_point(pixel, pose, material['top_z_mm'])[:2]
            if np.linalg.norm(point - stop_window[0]) <= stop_window[1]:
                points.append(point)
        if len(points) != 1:
            points = []
    if (
        not points
        and stop_window is not None
        and str(material['color']) == '3'
        and pose[1] < 12.0
    ):
        # 仅高位蓝色漏检时补亮度。圆面颜色仍用原图验收，不能把浅蓝或黑色提亮成深蓝。
        lookup = np.minimum(np.arange(256) * 1.5, 255).astype(np.uint8)
        if prepared is None:
            boosted = geometry.undistort_scaled(cv2.LUT(frame, lookup), scale)
        else:
            boosted = cv2.resize(
                cv2.LUT(prepared, lookup),
                None,
                fx=scale,
                fy=scale,
                interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR,
            )
        left, top = origin.astype(int)
        boosted = boosted[top : top + image.shape[0], left : left + image.shape[1]]
        recovered = target_circles(boosted, '3', detector, color_mask, 36)
        if len(recovered) == 1:
            row = recovered[0]
            u, v = round(row['u']), round(row['v'])
            face = image[max(0, v - 5) : v + 6, max(0, u - 5) : u + 6]
            if face.size:
                hsv = cv2.cvtColor(face, cv2.COLOR_BGR2HSV)
                hue, saturation, value = cv2.split(hsv)
                deep_blue = (
                    (hue >= 109) & (hue <= 135) & (saturation >= 80) & (value >= 18)
                )
                if np.mean(deep_blue) >= 0.75:
                    pixel = (
                        np.array([row['u'], row['v']]) + origin + 0.5
                    ) / scale - 0.5
                    point = geometry.plane_point(pixel, pose, material['top_z_mm'])[:2]
                    if np.linalg.norm(point - stop_window[0]) <= stop_window[1]:
                        return [point]

        # 保持高位的常规精识别优先，漏检才从深蓝顶面补一个完整外缘。
        blue_rims = dark_blue_top_rims(frame, projected_radius)
        if blue_rims:
            pixel = np.array([[[blue_rims[0]['u'], blue_rims[0]['v']]]], dtype=float)
            corrected = cv2.undistortPoints(
                pixel, geometry.k, geometry.distortion, P=geometry.k
            )
            point = geometry.plane_point(corrected[0, 0], pose, material['top_z_mm'])[
                :2
            ]
            if np.linalg.norm(point - stop_window[0]) <= stop_window[1]:
                return [point]
    if stop_window is not None and predicted is not None and pose[1] >= 24.0:
        # 低位只恢复已关联的物块。原图完整外缘可覆盖归一化搜索之外的大尺寸，
        # 颜色阈值不变，转盘区域和与上一圆心的距离都在机械基座坐标中检查。
        from indexed_stop_pick import DIRECT_ASSOCIATION_MM

        if any(np.linalg.norm(p - predicted) <= DIRECT_ASSOCIATION_MM for p in points):
            return points
        mask = color_mask(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), material['color'])
        rims = complete_color_rims(mask, projected_radius, max_radius_ratio=2.00)
        if rims:
            pixels = np.array([[[row['u'], row['v']]] for row in rims], dtype=float)
            corrected = cv2.undistortPoints(
                pixels, geometry.k, geometry.distortion, P=geometry.k
            )
            rim_points = [
                geometry.plane_point(pixel[0], pose, material['top_z_mm'])[:2]
                for pixel in corrected
            ]
            nearby = [
                p
                for p in rim_points
                if np.linalg.norm(p - stop_window[0]) <= stop_window[1]
                and np.linalg.norm(p - predicted) <= DIRECT_ASSOCIATION_MM
            ]
            if len(nearby) == 1:
                return nearby
    return points


def detect_all(frame, geometry, pose, materials):
    """总览三色共享原图和去畸变；保持原始分辨率、各物料高度反解。"""
    if [frame.shape[1], frame.shape[0]] != geometry.c['image_size']:
        raise ValueError('DYNAMIC IMAGE SIZE')
    prepared = geometry.undistort(frame)
    return {
        str(color): detect(
            frame, geometry, pose, dict(material, color=str(color)), prepared=prepared
        )
        for color, material in materials.items()
    }


def overview_color_mask(hsv, color):
    from recognition import color_mask

    mask = color_mask(hsv, str(color))
    if str(color) == '6':
        # 自动曝光的总览帧中，盘边阴影也会落入浅蓝色相范围。
        # 追踪采用短曝光，浅蓝顶面的反光区域需要保留较低饱和度。
        mask[hsv[:, :, 1] < 125] = 0
    return mask


def coarse_color_stops(frame, geometry, pose, materials, centers):
    """颜色块仅选择搜索停位，允许截边；输出名义停位，绝非抓取坐标。"""
    h, w = frame.shape[:2]
    if [w, h] != geometry.c['image_size']:
        raise ValueError('DYNAMIC IMAGE SIZE')
    small = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    result = {}
    for color, material in materials.items():
        mask = overview_color_mask(hsv, color)
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
        choices = []
        for j in range(1, count):
            if stats[j, cv2.CC_STAT_AREA] < 100:
                continue
            uv = centroids[j] * [w / 320, h / 240]
            uv = cv2.undistortPoints(
                np.asarray(uv, float).reshape(1, 1, 2),
                geometry.k,
                geometry.distortion,
                P=geometry.k,
            ).reshape(2)
            point = geometry.plane_point(uv, pose, material['top_z_mm'])[:2]
            distances = np.linalg.norm(np.asarray(centers) - point, axis=1)
            order = np.argsort(distances)
            # 侧壁/截边质心只提供方向：距停位过远或两个停位难分就不猜。
            if (
                distances[order[0]] <= 80
                and distances[order[1]] - distances[order[0]] >= 25
            ):
                choices.append(int(order[0]))
        slots = set(choices)
        result[str(color)] = (
            [np.asarray(centers[next(iter(slots))]).copy()] if len(slots) == 1 else []
        )
    # 黑色易与阴影混淆：只把另两种颜色的唯一不同停位用于补全搜索。
    # 推断输出依旧是名义停位，overview结束后必须重新精识别，不能作为闭爪证据。
    if not result.get('5'):
        known = {}
        for color, points in result.items():
            if color != '5' and len(points) == 1:
                known[color] = int(
                    np.argmin(np.linalg.norm(np.asarray(centers) - points[0], axis=1))
                )
        if len(known) == 2 and len(set(known.values())) == 2:
            remaining = ({0, 1, 2} - set(known.values())).pop()
            result['5'] = [np.asarray(centers[remaining]).copy()]
    return result


def center_color_hint(frame, geometry, pose, material, disk_center):
    """颜色块给出盘面方向。截边质心只用于高位靠近。"""
    h, w = frame.shape[:2]
    small = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA)
    mask = overview_color_mask(
        cv2.cvtColor(small, cv2.COLOR_BGR2HSV), material['color']
    )
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
    regions = [i for i in range(1, count) if stats[i, cv2.CC_STAT_AREA] >= 100]
    regions.sort(key=lambda i: stats[i, cv2.CC_STAT_AREA], reverse=True)
    if not regions or (
        len(regions) > 1
        and stats[regions[1], cv2.CC_STAT_AREA]
        >= 0.35 * stats[regions[0], cv2.CC_STAT_AREA]
    ):
        return None
    uv = centroids[regions[0]] * [w / 320, h / 240]
    uv = cv2.undistortPoints(
        uv.reshape(1, 1, 2), geometry.k, geometry.distortion, P=geometry.k
    )[0, 0]
    point = geometry.plane_point(uv, pose, material['top_z_mm'])[:2]
    direction = point - disk_center
    distance = np.linalg.norm(direction)
    if not 45 <= distance <= 150:
        return None
    return disk_center + direction * (100 / distance)


def overview_observation(frame, geometry, pose, material, materials, planner, detector):
    """总览颜色优先；方向/剩余停位假设不进入精定位候选列表。"""
    hint = center_color_hint(frame, geometry, pose, material, planner.disk_center)
    if hint is not None:
        return [], hint, 'color_region'
    if str(material['color']) == '5':
        # 只用两种不同非黑颜色分别落在唯一不同停位的证据。
        # 剩余停位只是搜索假设，仍须连续帧确认并在近处重新识别黑顶面。
        other = {c: m for c, m in materials.items() if str(c) != '5'}
        groups = coarse_color_stops(frame, geometry, pose, other, planner.centers)
        if len(groups.get('5', [])) == 1:
            return [], groups['5'][0], 'remaining_stop_hypothesis'
    points = detector(
        frame, geometry, pose, material, None, stop_window=planner.disk_window
    )
    return points, None, 'circle_fallback'


class DynamicPickService:
    def __init__(self, cameras, port, config=None, calibration_trial=False):
        self.cameras, self.port, self.config = cameras, port, config
        self.calibration_trial = calibration_trial
        self.session = None
        self.reader = None
        self.frame_archive = None
        self.overview_hint_source = None
        self.last_command = time.monotonic()

    def load(self):
        config = self.config
        if config is None:
            path = Path(
                os.getenv(
                    'SWUST_DYNAMIC_CONFIG',
                    str(Path(__file__).with_name('dynamic_pick_calibration.json')),
                )
            )
            config = json.loads(path.read_text(encoding='utf-8'))
        if config.get('dot_grid_mapping') is not None:
            from dot_grasp_mapping import merge_runtime

            config = merge_runtime(
                config, config['dot_grid_mapping'], self.calibration_trial
            )
        if (
            config.get('schema') != 1
            or config.get('mount_revision') != 'guide-forward-25-v1'
        ):
            raise ValueError('DYNAMIC MOUNT CAL')
        if config.get('calibration_trial') and not self.calibration_trial:
            raise ValueError('TRIAL CONFIG IS NOT FORMAL')
        # 实车调试用于取得时延/扫掠证据，不能要求取得证据之后才允许调试。
        # 双重试验开关+专用V5策略授权；未验收标志仍保留，不扩展至动态追抓。
        self.unverified_indexed_trial = (
            self.calibration_trial
            and config.get('calibration_trial') is True
            and config.get('pick_strategy') == 'indexed_stop_v5'
            and config.get('trial_policy') == 'indexed_v5_measure_timing_and_clearance'
        )
        for name in (
            'hand_eye_validated',
            'timing_validated',
            'swept_volume_validated',
            'capture_validated',
        ):
            if self.unverified_indexed_trial and name in (
                'timing_validated',
                'swept_volume_validated',
            ):
                continue
            if (
                name == 'capture_validated'
                and self.calibration_trial
                and config.get('calibration_trial') is True
            ):
                continue  # 仅专用单次试验允许尚无成功记录，其余验收保持不变。
            if config.get(name) is not True:
                raise ValueError('DYNAMIC NEED CAL: ' + name)
        self.geometry = Geometry(config)
        self.limits = Limits(**config['limits'])
        if (
            self.limits.max_frame_age > 0.50
            or not 0.04 <= self.limits.close_seconds <= 0.4
        ):
            raise ValueError('DYNAMIC TIME BUDGET')
        for name in (
            'camera_latency_seconds',
            'feedback_latency_seconds',
            'command_latency_seconds',
            'encoder_latency_seconds',
        ):
            if not math.isfinite(config[name]) or not 0 <= config[name] <= 0.1:
                raise ValueError('DYNAMIC LATENCY')
        self.settings = config
        # 默认使用受反馈附近步长约束的连续下降，旧配置可显式关闭对照。
        self.settings.setdefault('pipelined_descent', True)
        self.continuous = config.get('continuous_follow', False) is True
        lane = config.get('capture_lane')
        self.lane = CaptureLane(lane, self.geometry) if lane else None
        closure = config.get('closure_geometry')
        rolling = config.get('rolling_follow')
        if rolling:
            rates = np.asarray(rolling.get('axis_rates'), float)
            period = float(rolling.get('period_seconds', 0))
            if (
                not self.continuous
                or not closure
                or rolling.get('validated') is not True
                or rates.shape != (3,)
                or not np.isfinite(rates).all()
                or np.any(rates <= 0)
                or rates[2] > 400
                or not 0.01 <= period <= 0.08
            ):
                raise ValueError('ROLLING FOLLOW NEED CAL')
            dwell = rolling.get('minimum_dwell_seconds')
            if dwell is not None and (not math.isfinite(dwell) or dwell <= 0):
                raise ValueError('DWELL CAL')
        if lane and not closure:
            raise ValueError('CAPTURE LANE NEED CLOSURE CAL')
        if closure:
            if (
                closure.get('validated') is not True
                or not 0 < closure['material_radius_mm'] < closure['open_radius_mm']
                or not 0 < closure['center_tolerance_mm'] <= 3
                or not np.isfinite(
                    [
                        closure['material_radius_mm'],
                        closure['open_radius_mm'],
                        closure['center_tolerance_mm'],
                    ]
                ).all()
            ):
                raise ValueError('CLOSURE NEED CAL')

    def close(self):
        if self.reader is not None:
            self.reader.close()
            self.reader = None
        self.session = None

    def poll(self):
        now = time.monotonic()
        if self.reader is None:
            return
        # 两端分别监督接收方向；计算完成不是收到新遥测，不能为断流续期。
        # 同步推理期间无法执行poll，恢复前台后才检查；MCU仍独立监督命令断流。
        idle_since = self.last_command
        if self.closing:
            if getattr(self, 'close_confirmation', False):
                if now - idle_since > COMMAND_GAP_SECONDS or (
                    not self.timeout_skip_enabled()
                    and now - self.started_at > self.limits.timeout_seconds
                ):
                    self.cancel()
                return
            # 给闭合及MCU收尾留出结果时限；V3闭合期间仍处理遥测与短程跟随。
            if now - self.close_sent_at > self.limits.close_seconds + 0.8:
                print('DYNAMIC close result timeout', flush=True)
                self.cancel()
        elif now - idle_since > COMMAND_GAP_SECONDS or (
            not self.timeout_skip_enabled()
            and now - self.started_at > self.limits.timeout_seconds
        ):
            self.cancel()

    def timeout_skip_enabled(self):
        return getattr(self, 'indexed', None) is not None and self.settings.get(
            'indexed_search', {}
        ).get('timeout_skip_enabled', False)

    def cancel(self):
        if self.session is not None and self.last_sequence is not None:
            self.port.write(packet(self.session, self.last_sequence, 3))
        self.close()

    def _start_pick_session(self, version, batch, session, seq, color, now):
        """按固件协议版本建立抓取会话。首帧只完成相机交接，下一条遥测才开始跟踪。"""
        self.close_confirmation = version in ('4', '5', '6', '7')
        from indexed_stop_pick import IndexedStopPick

        self.indexed = (
            IndexedStopPick(
                self.settings.get('indexed_search'),
                self.geometry,
                self.limits,
                calibration_trial=self.calibration_trial,
            )
            if version in ('5', '6', '7')
            else None
        )
        if self.indexed is not None:
            self.indexed.set_pick_batch(batch)
            self.indexed.full_descent = version in ('6', '7')
            self.indexed.full_travel = version == '7'
        if self.continuous and version not in ('3', '4', '5', '6', '7'):
            raise ValueError('DYNAMIC NEED NONBLOCKING MCU V3')
        self.session = session
        self.compute_source = None
        self.color = color
        self.last_sequence = None
        self.last_mcu_ms = None
        from dynamic_clock import TelemetryClock

        self.telemetry_clock = TelemetryClock(self.settings['feedback_latency_seconds'])
        self.last_frame = None
        self.exposure_after = float('-inf')
        self.indexed_handoff_goal = None
        self.last_pose = None
        self.indexed_pose = None
        self.stable_since = None
        self.closing = False
        self.close_accepted = False
        self.started_at = now
        self.timeout_budget_accepted = False
        self.last_report = 0
        self.history = ArmPoseHistory(0.12)
        orbit = self.settings.get('target_orbit')
        self.tracker = (
            CircularTracker(self.limits, orbit) if orbit else Tracker(self.limits)
        )
        from dynamic_inference import InferenceBackend

        self.backend = InferenceBackend(self.settings, detect)
        self.material = dict(self.settings['materials'][str(color)], color=str(color))
        if self.timeout_skip_enabled():
            budget = self.limits.timeout_seconds
            if not 1 <= budget <= 300 or not float(budget).is_integer():
                raise ValueError('DYNAMIC PICK TIMEOUT RANGE')
            # action 10 末字段为整秒；主控从本槽开始计时，重试不续期。
            self.port.write(packet(session, seq, 10, close_ms=budget))
        try:
            # 预热线程退出后才启动带曝光时延的正式读帧线程。
            # 不复用预热图，仍由新鲜图像与遥测共同建立姿态配对。
            stop_warm_reader = getattr(self.cameras, 'stop_material_warm_reader', None)
            if stop_warm_reader is not None:
                try:
                    stop_warm_reader()
                except RuntimeError as exc:
                    raise ValueError('DYNAMIC PREWARM HANDOFF BLOCKED') from exc
            capture = self.cameras.material()
            if self.indexed is not None:
                self.switch_indexed_exposure(self.indexed.overview_pending)
            self.reader = LatestFrame(capture, self.settings['camera_latency_seconds'])
        except Exception:
            # 打开失败不能留下“已有session、却没有reader”的半初始化状态。
            self.session = None
            raise
        self.last_sequence = seq
        if not self.timeout_skip_enabled():
            self.hold(session, seq)

    def handle(self, command):
        """处理一条主控消息。预算确认、闭爪回执和结束消息独立于遥测驱动的抓取循环。"""
        fields = command.split(',')
        if fields[0] == '#T':
            if (
                len(fields) == 3
                and self.session is not None
                and int(fields[1]) == self.session
                and self.timeout_skip_enabled()
                and int(fields[2]) == int(self.limits.timeout_seconds)
            ):
                self.timeout_budget_accepted = True
            return
        if fields[0] == '#A':
            if (
                len(fields) == 4
                and self.session is not None
                and self.closing
                and int(fields[1]) == self.session
                and int(fields[2]) == self.close_sequence
                and fields[3] == 'ACCEPTED'
            ):
                if not self.close_accepted:
                    self.close_accepted_at = time.monotonic()
                self.close_accepted = True
            return
        if fields[0] == '#X':
            if len(fields) == 3 and int(fields[1]) == self.session:
                print('DYNAMIC completed:', command, flush=True)
                self.close()
            return
        batch = None
        if fields[0] == '#D' and len(fields) == 12:
            if fields[-1] not in ('0', '1'):
                return
            batch = int(fields[-1])
            fields = fields[:-1]
        if (
            fields[0] != '#D'
            or len(fields) != 11
            or fields[-1] not in ('2', '3', '4', '5', '6', '7')
        ):
            return
        self.last_decision = (
            None  # 搜索/返回不沿用上一次跟随判断，避免日志伪装成新验收。
        )
        session, seq, color = map(int, fields[1:4])
        stamp_ms = int(fields[4])
        pose = np.array([float(x) for x in fields[5:8]])
        ages = np.array([int(x) / 1000.0 for x in fields[8:10]])
        now = time.monotonic()
        self.last_command = now
        try:
            if self.session != session:
                self.close()
                self.load()
                if self.unverified_indexed_trial:
                    print(
                        'DYNAMIC TRIAL: timing/clearance UNVERIFIED; latency values are estimates',
                        flush=True,
                    )
            if color == 5 and self.settings.get('indexed_search', {}).get(
                'skip_black_pick', False
            ):
                # 专用跳过指令；固件检查颜色、会话和时效，不伪造闭爪成功。
                self.session = session
                self.color = color
                self.last_sequence = seq
                self.port.write(packet(session, seq, 9))
                return
            if self.unverified_indexed_trial and fields[-1] not in ('5', '6', '7'):
                raise ValueError('UNVERIFIED TRIAL REQUIRES V5')
            if self.session != session:
                self._start_pick_session(
                    version=fields[-1],
                    batch=batch,
                    session=session,
                    seq=seq,
                    color=color,
                    now=now,
                )
                return  # 相机打开可能耗时；下一条新鲜遥测才建立时钟锚点。
            if (
                color != self.color
                or not np.isfinite(pose).all()
                or np.any(ages < 0)
                or np.any(ages > 0.12)
            ):
                raise ValueError('DYNAMIC SESSION')
            if (
                self.last_sequence is not None
                and not 0 < ((seq - self.last_sequence) & 65535) < 32768
            ):
                return
            self.last_sequence = seq
            if self.timeout_skip_enabled() and not self.timeout_budget_accepted:
                self.port.write(
                    packet(session, seq, 10, close_ms=self.limits.timeout_seconds)
                )
                return  # 等主控确认预算；重发配置不会延长主控的单块截止时间。
            if now - self.started_at > self.limits.timeout_seconds:
                if self.timeout_skip_enabled():
                    self.port.write(packet(session, seq, 11))
                    return  # 主控先恢复空爪高位，再进入下一槽；等待结束回执。
                raise ValueError('DYNAMIC TASK TIMEOUT')
            feedback_time, clock_state, clock_lag = self.telemetry_clock.update(
                stamp_ms, now
            )
            self.last_mcu_ms = stamp_ms
            if clock_state in ('reanchor', 'late'):
                # 重建映射后，旧曝光姿态不可继续插值；迟包也不发送追踪目标。
                self.history = ArmPoseHistory(0.12)
                self.last_frame = None
                self.tracker.reset()
                self.last_pose = None
                self.stable_since = None
                if self.indexed is not None:
                    self.indexed.reset_observation()
                print(
                    'DYNAMIC CLOCK WAIT: state=%s seq=%d lag_ms=%.1f'
                    % (clock_state, seq, clock_lag * 1000),
                    flush=True,
                )
                self.port.write(packet(session, seq, 0))
                return
            for name, value, age in zip(('push_mm', 'lift_mm'), pose[:2], ages):
                self.history.append_axis(
                    name,
                    feedback_time - age - self.settings['encoder_latency_seconds'],
                    value,
                )
            self.history.append_axis('yaw_deg', feedback_time, pose[2])
            self.indexed_pose = pose.copy()
            if self.indexed is not None:
                if self.closing and not self.close_accepted:
                    # 串口和识别共用前台。等确认时先消费串口，避免一轮推理挡住已到的ACK。
                    self.check_close_receipt(now)
                    return
                if self.black_descent_committed():
                    if not self.direct_close_from_feedback(session, seq, pose, now):
                        self.advance_indexed_descent(session, seq, now)
                    return  # 黑色下降后只用轴反馈完成既定行程，不再消费视觉结果。
                if (
                    self.indexed.direct_descent_active
                    and self.direct_close_from_feedback(session, seq, pose, now)
                ):
                    return
                bounded_pose = self.indexed.execution_pose(pose)
                if (
                    not np.array_equal(pose[:2], bounded_pose[:2])
                    and now - getattr(self, 'last_feedback_range_report', float('-inf'))
                    >= 0.5
                ):
                    print(
                        'DYNAMIC FEEDBACK RANGE seq=%d push_mm=%.2f lift_mm=%.2f planning=%.2f,%.2f'
                        % (seq, pose[0], pose[1], bounded_pose[0], bounded_pose[1]),
                        flush=True,
                    )
                    self.last_feedback_range_report = now
                travel = self.indexed.travel_step(pose, self.closing)
                if travel is not None:
                    # 途中过期图不能反复撤销高位搜索移动；到位后恢复严格图像验收。
                    action, goal = travel
                    self.port.write(packet(session, seq, action, goal, 0, 0))
                    self.last_goal = goal.copy()
                    if now - self.last_report >= 0.5:
                        print(
                            'DYNAMIC TRAVEL phase=%s push=%.2f goal=%.2f'
                            % (self.indexed.phase, pose[0], goal[0]),
                            flush=True,
                        )
                        self.last_report = now
                    return
            if self.closing and self.indexed is None:
                self.check_close_receipt(now)
                if self.continuous or self.close_confirmation:
                    self.closing_follow(session, seq, pose, now)
                return
            result = self.reader.snapshot(self.history.latest_common_time())
            if result is None:
                self.hold(session, seq)
                return
            stamp, frame = result
            if stamp < self.exposure_after:
                self.keep_indexed_handoff(session, seq, now)
                return  # 曝光切换与到观察位并行，只用稳定后的新帧。
            if not 0 <= now - stamp <= self.limits.max_frame_age:
                self.hold(session, seq)
                return
            if stamp == self.last_frame:
                if self.indexed is not None and self.indexed.direct_descent_active:
                    self.advance_indexed_descent(session, seq, now)
                else:
                    self.keep_indexed_handoff(session, seq, now)
                return  # 同一帧只做一次跟踪或闭爪验收。
            try:
                exposure = self.history.at(stamp)
            except ValueError:
                self.hold(session, seq)
                return
            self.last_frame = stamp
            capture_pose = [exposure[k] for k in ('push_mm', 'lift_mm', 'yaw_deg')]
            previous = None
            if (
                self.tracker.stamp is not None
                and stamp - self.tracker.stamp > self.limits.max_frame_age
            ):
                # 丢失期间停止旧预测；在本次任务总超时内重新识别并重新积累稳定证据。
                self.tracker.reset()
                self.last_pose = None
                self.stable_since = None
            if (
                self.indexed is None
                and self.tracker.count >= 3
                and stamp >= self.tracker.stamp
            ):
                previous = self.tracker.predict(stamp)
            self.overview_points = None
            self.overview_hint_source = None
            overview_hint = None
            self.compute_source = None
            self.backend.last_source = None
            inference_started = time.perf_counter()
            input_age_ms = (time.monotonic() - stamp) * 1000
            if self.indexed is not None and self.indexed.overview_pending:
                # 移向总览位时不反复传三色图；曝光时和当前姿态均到位才做总览。
                goal = self.indexed.overview_pose
                arrived = all(
                    np.max(np.abs(np.asarray(q) - goal) / [2.0, 1.0, 0.8]) <= 1
                    for q in (capture_pose, pose)
                )
                if arrived and self.indexed.center_only:
                    candidates, overview_hint, self.overview_hint_source = (
                        overview_observation(
                            frame,
                            self.geometry,
                            capture_pose,
                            self.material,
                            self.settings['materials'],
                            self.indexed,
                            self.backend.detect,
                        )
                    )
                    self.compute_source = self.backend.last_source or 'jetson'
                elif arrived:
                    self.overview_points = coarse_color_stops(
                        frame,
                        self.geometry,
                        capture_pose,
                        self.settings['materials'],
                        self.indexed.centers,
                    )
                    candidates = self.overview_points.get(str(self.color), [])
                    self.compute_source = 'jetson'
                else:
                    candidates = []
            elif self.indexed is not None and not self.geometry.c.get(
                'plane_rectified'
            ):
                # 停位只决定相机去哪观察，当前视野中的整个转盘都可精定位。
                # 高位对中也使用近期目标提示；失效时仍由检测器回退全盘搜索。
                previous_center = (
                    self.indexed.predicted_tracking_point(stamp)
                    if self.indexed.tracking_stamp is not None
                    and 0
                    <= stamp - self.indexed.tracking_stamp
                    <= self.limits.max_frame_age
                    else None
                )
                candidates = self.backend.detect(
                    frame,
                    self.geometry,
                    capture_pose,
                    self.material,
                    previous_center,
                    stop_window=self.indexed.disk_window,
                )
            else:
                candidates = self.backend.detect(
                    frame, self.geometry, capture_pose, self.material, previous
                )
            self.compute_source = (
                'jetson'
                if overview_hint is not None
                else self.compute_source or self.backend.last_source
            )
            now = time.monotonic()
            inference_ms = (time.perf_counter() - inference_started) * 1000
            if now - getattr(self, 'last_timing_report', 0) >= 1:
                print(
                    'DYNAMIC TIMING: stage=%s input_age_ms=%.1f compute_ms=%.1f result_age_ms=%.1f'
                    % (
                        'overview'
                        if self.indexed is not None and self.indexed.overview_pending
                        else 'precise',
                        input_age_ms,
                        inference_ms,
                        (now - stamp) * 1000,
                    ),
                    flush=True,
                )
                self.last_timing_report = now
            if now - stamp > self.limits.max_frame_age:
                self.compute_source = None
                if now - self.last_report >= 0.5:
                    print(
                        'DYNAMIC WAIT: inference_frame_age_ms=%.1f'
                        % ((now - stamp) * 1000),
                        flush=True,
                    )
                    self.last_report = now
                self.hold(session, seq)
                return
            if self.indexed is not None:
                was_overview = self.indexed.overview_pending
                self.indexed_command(
                    session,
                    seq,
                    pose,
                    stamp,
                    candidates,
                    now,
                    frame,
                    capture_pose,
                    overview_hint,
                )
                if was_overview != self.indexed.overview_pending:
                    self.switch_indexed_exposure(self.indexed.overview_pending)
                return
            # 返回动作也通过同一三轴目标协议；无目标时不能卡在左侧等下一圈。
            # 多候选不猜颜色身份，按丢失处理。恢复过程中不接受新目标打断抬升。
            lane_candidate = None
            if candidates and (previous is not None or len(candidates) == 1):
                lane_candidate = (
                    min(candidates, key=lambda p: np.linalg.norm(p - previous))
                    if previous is not None
                    else candidates[0]
                )
                if (
                    previous is not None
                    and np.linalg.norm(lane_candidate - previous)
                    > self.limits.max_prediction_error
                ):
                    lane_candidate = None  # 不用关联失败的候选续期目标可见时间。
            if self.lane is not None and self.lane_move(
                session, seq, pose, now, stamp, lane_candidate
            ):
                return
            if not candidates:
                self.hold(session, seq)
                return
            # 多个同色候选且没有历史时不随意选一个；已有目标按基座距离关联。
            if previous is None and len(candidates) != 1:
                self.hold(session, seq)
                return
            point = (
                min(candidates, key=lambda p: np.linalg.norm(p - previous))
                if previous is not None
                else candidates[0]
            )
            if (
                previous is not None
                and np.linalg.norm(point - previous) > self.limits.max_prediction_error
            ):
                self.hold(session, seq)
                return
            fresh = self.tracker.observe(str(color), stamp, point, now)
            if not fresh:
                self.hold(session, seq)
                return
            self.command(session, seq, pose, feedback_time, stamp)
        except (OSError, ValueError, KeyError, TypeError, cv2.error) as exc:
            print('DYNAMIC abort:', str(exc), flush=True)
            # 保留具体文件和行号，避免实车仅留下无法定位的类型错误。
            traceback.print_exc()
            self.port.write(packet(session, seq, 3))
            self.close()

    def switch_indexed_exposure(self, overview):
        if os.getenv(
            'SWUST_GRIPPER_PHASE_EXPOSURE'
        ) == '1' and self.cameras.set_material_exposure(overview, self.color):
            self.exposure_after = time.monotonic() + (0.12 if overview else 0.08)

    def indexed_command(
        self,
        session,
        seq,
        pose,
        stamp,
        candidates,
        now,
        frame=None,
        capture_pose=None,
        overview_hint=None,
    ):
        """V5独立停留抓取，不进入连续运动截获/预测下降分支。"""
        if self.closing:
            self.check_close_receipt(now)
        # 主控独立检查闭合计时和PWM到位。视觉使用ACK后的新鲜图复核位置，
        # 不再从ACK到达电脑时额外重复等一整段闭合时间。
        complete = (
            self.closing
            and self.close_accepted
            and stamp >= self.close_accepted_at
            and now >= self.close_sent_at + self.limits.close_seconds
        )
        handoff = self.indexed_handoff_active(now)
        decision = self.indexed.step(
            pose,
            stamp,
            candidates,
            now,
            self.material,
            self.closing,
            complete,
            getattr(self, "overview_points", None),
            overview_hint,
            coast_on_loss=handoff,
        )
        archive_path = (
            os.getenv('SWUST_RAW_PICK_ARCHIVE') if self.calibration_trial else None
        )
        if decision is None:
            self.keep_indexed_handoff(session, seq, now)
            if self.indexed.direct_descent_active:
                self.advance_indexed_descent(session, seq, now)
                if (
                    archive_path
                    and frame is not None
                    and capture_pose is not None
                    and now - getattr(self, 'last_gap_archive', float('-inf')) >= 0.5
                ):
                    self.last_gap_archive = now
                    self.archive_indexed_frame(
                        archive_path,
                        frame,
                        capture_pose,
                        candidates,
                        seq,
                        pose,
                        None,
                        None,
                        now - stamp,
                    )
            return
        action, goal = decision
        if action == 7 and self.indexed.phase in ('overview_target', 'center_probe'):
            if getattr(self, 'indexed_handoff_goal', None) is None:
                self.indexed_handoff_deadline = now + 0.8
            self.indexed_handoff_goal = goal.copy()
        else:
            self.indexed_handoff_goal = None
        close_value = self.limits.close_seconds * 1000
        if (
            action == 6
            and self.indexed.cadence.enabled
            and not self.black_descent_committed()
        ):
            action = 8  # 节拍下降：末字段为剩余停留窗口，固件首次锁定，重复包不续期。
            close_value = self.indexed.cadence.wire_window(now)
        command = packet(session, seq, action, goal, (now - stamp) * 1000, close_value)
        self.port.write(command)
        self.last_goal = goal.copy()
        # 仅新鲜图的高位移动允许跨过短暂读帧空隙；等待不得刷新这个期限。
        self.indexed_goal_stamp = stamp if action in (1, 7) else None
        self.last_decision = dict(
            phase=self.indexed.phase,
            search_index=int(self.indexed.index),
            visited=sorted(self.indexed.visited),
            close_requested=action == 2,
            overview_reason=self.indexed.overview_reason,
            overview_hint_source=self.overview_hint_source,
            overview_colors=self.indexed.overview_colors,
        )
        if now - self.last_report >= 0.5 or action in (2, 4):
            if self.indexed.requested_push_mm is not None:
                print(
                    'DYNAMIC LIMIT ATTEMPT seq=%d requested_push_mm=%.2f command_push_mm=%.2f action=%d'
                    % (seq, self.indexed.requested_push_mm, goal[0], action),
                    flush=True,
                )
            print(
                'DYNAMIC INDEXED phase=%s stop=%d candidates=%d age_ms=%.1f action=%d mode=%s '
                'samples=%d stopped=%d xy_hold=%d lift_mm=%.2f lift_goal_mm=%.2f '
                'push_mm=%.2f push_goal_mm=%.2f'
                % (
                    self.indexed.phase,
                    self.indexed.index,
                    len(candidates),
                    (now - stamp) * 1000,
                    action,
                    'direct' if self.indexed.direct_grasp else 'stop',
                    len(self.indexed.samples),
                    not self.indexed.direct_grasp and self.indexed.anchor is not None,
                    self.indexed.aligned_joints is not None,
                    pose[1],
                    goal[1],
                    pose[0],
                    goal[0],
                ),
                flush=True,
            )
            cadence = self.indexed.cadence
            if cadence.enabled:
                print(
                    'DYNAMIC CADENCE state=%s samples=%d remaining_ms=%.0f budget_ms=%.0f wait_stop=%s'
                    % (
                        cadence.status(now),
                        len(cadence.samples),
                        cadence.remaining(now) * 1000,
                        cadence.budget * 1000,
                        self.indexed.cadence_wait_index,
                    ),
                    flush=True,
                )
            self.last_report = now
        if action == 5:
            self.closing = False
            self.close_accepted = False
        elif action == 2:
            self.remember_indexed_close(command, seq, now)
        if archive_path and frame is not None:
            self.archive_indexed_frame(
                archive_path,
                frame,
                capture_pose,
                candidates,
                seq,
                pose,
                goal,
                action,
                now - stamp,
            )

    def indexed_handoff_active(self, now):
        return (
            getattr(self, 'indexed_handoff_goal', None) is not None
            and now < self.indexed_handoff_deadline
            and not self.closing
            and not self.indexed.overview_pending
            and not self.indexed.direct_descent_active
        )

    def keep_indexed_handoff(self, session, seq, now):
        if not self.indexed_handoff_active(now):
            return False
        # MCU对相同观察目标去重。此包只维持已有有限行程，不提供新视觉证据。
        self.port.write(packet(session, seq, 7, self.indexed_handoff_goal))
        return True

    def remember_indexed_close(self, command, seq, now):
        self.closing = True
        self.close_accepted = self.close_retried = False
        self.close_packet = command
        self.close_sequence = seq
        self.close_sent_at = now
        self.close_grasp_z = (
            self.indexed.direct_grasp_z
            if self.indexed.direct_descent_active
            else self.material['grasp_z_mm']
        )

    def black_descent_committed(self):
        return (
            str(getattr(self, 'color', '')) == '5'
            and self.indexed is not None
            and self.indexed.direct_descent_active
        )

    def direct_close_from_feedback(self, session, seq, pose, now):
        # 快速模式按高度闭爪；停稳模式还要通过新鲜观测和水平对中验收。
        if self.closing:
            if (
                self.close_accepted
                and now - self.close_sent_at >= self.limits.close_seconds
            ):
                # 主控仍需同时验收自己的闭合计时和PWM到位，才允许抬升。
                self.port.write(packet(session, seq, 4))
                return True
            return False
        if (
            not self.black_descent_committed()
            and self.indexed.cadence.enabled
            and self.indexed.direct_descent_active
            and self.indexed.cadence.remaining(now) <= 0
        ):
            action, goal = self.indexed.retreat(pose)
            self.port.write(packet(session, seq, action, goal))
            return True
        # 两种模式共用已锁定高度，停稳模式的视觉条件由控制器检查。
        goal = self.indexed.direct_height_goal(
            pose, now, committed=self.black_descent_committed()
        )
        if goal is None:
            return False
        command = packet(
            session, seq, 2, goal, close_ms=self.limits.close_seconds * 1000
        )
        self.port.write(command)
        self.last_goal = goal.copy()
        self.indexed.phase = 'close_stationary'
        self.remember_indexed_close(command, seq, now)
        print(
            'DYNAMIC CLOSE AT DEPTH seq=%d stop=%d lift_mm=%.2f target_mm=%.2f'
            % (seq, self.indexed.index, pose[1], goal[1]),
            flush=True,
        )
        return True

    def archive_indexed_frame(
        self, path, frame, capture_pose, candidates, seq, pose, goal, action, age
    ):
        if self.frame_archive is None:
            from raw_pick_archive import RawPickArchive

            self.frame_archive = RawPickArchive(path)
        camera_from_base = np.linalg.inv(self.geometry.camera(capture_pose))

        def project(point):
            camera_point = (
                camera_from_base @ np.r_[point, self.material['top_z_mm'], 1.0]
            )[:3]
            if camera_point[2] <= 0:
                return None
            # 留档是原始图，标记坐标需要加回镜头畸变。
            pixel = cv2.projectPoints(
                camera_point.reshape(1, 3),
                np.zeros(3),
                np.zeros(3),
                self.geometry.k,
                self.geometry.distortion,
            )[0].reshape(2)
            return pixel.tolist() if np.isfinite(pixel).all() else None

        selected = (
            self.indexed.tracking_point
            if action is not None and self.indexed.samples
            else None
        )
        self.frame_archive.submit(
            frame,
            dict(
                requested_exposure_us=getattr(
                    self.cameras, 'material_exposure_us', None
                ),
                session=self.session,
                sequence=seq,
                color=self.color,
                phase=self.indexed.phase,
                stop=int(self.indexed.index),
                action=action,
                age_ms=round(age * 1000, 1),
                capture_pose=list(capture_pose),
                pose=pose.tolist(),
                goal=None if goal is None else goal.tolist(),
                requested_push_mm=self.indexed.requested_push_mm,
                compute_source=getattr(self, 'compute_source', None),
                candidates_xy=[np.asarray(p).tolist() for p in candidates],
                candidates_uv=[project(p) for p in candidates],
                selected_uv=project(selected) if selected is not None else None,
            ),
        )

    def check_close_receipt(self, now):
        """只重发原编号、原目标，且不刷新原图像年龄；超出时效就中止。

        MCU只接受最近8条遥测的编号且只执行一次，重传不能把旧截获点变成新目标。
        有ACCEPTED后不再重发闭爪；连续模式由closing_follow继续发短程跟随。
        """
        if self.close_accepted:
            return
        elapsed = now - self.close_sent_at
        # V5留出一轮串口排队余量，仍早于固件340ms的命令失联处理。
        timeout = 0.24 if self.indexed is not None else 0.12
        if elapsed > timeout:
            raise ValueError('DYNAMIC CLOSE NOT ACCEPTED')
        if elapsed >= 0.06 and not self.close_retried:
            self.port.write(self.close_packet)
            self.close_retried = True

    def closing_follow(self, session, seq, pose, now):
        """闭合期间保持高度、继续小幅跟随；夹指遮挡只允许短时沿原目标预测。

        不能把夹指或侧壁的新候选直接当物块；必须与历史预测关联。
        图像断供超过原时效即中止，不能凭预测不断续期旧目标。
        """
        if (
            not getattr(self, 'close_confirmation', False)
            and now > self.close_sent_at + self.limits.close_seconds + 0.04
        ):
            return  # 已到预计闭合终点，等MCU结果，不能持续拖着夹住的物块移动。
        self._closing_follow_update(session, seq, pose, now)

    def _closing_follow_update(self, session, seq, pose, now):
        """一次新图关联与短程跟随；V4完成握手不使用仿真的接触真值。"""
        observed = False
        result = self.reader.snapshot(self.history.latest_common_time())
        if result is not None:
            stamp, frame = result
            if (
                stamp != self.last_frame
                and 0 <= now - stamp <= self.limits.max_frame_age
            ):
                exposure = self.history.at(stamp)
                capture_pose = [exposure[k] for k in ('push_mm', 'lift_mm', 'yaw_deg')]
                predicted = self.tracker.predict(stamp)
                points = self.backend.detect(
                    frame, self.geometry, capture_pose, self.material, predicted
                )
                self.last_frame = stamp
                point = associate_closing_target(self.tracker, stamp, points)
                if point is not None:
                    # 检测结束后的真实年龄也须验收；2mm仅用于开始闭合。
                    observed = self.tracker.observe(
                        str(self.color), stamp, point, time.monotonic()
                    )
        now = time.monotonic()  # 闭口识别也必须计入耗时，不能用检测前时间发旧指令。
        if (
            self.tracker.count < 3
            or now - self.tracker.stamp > self.limits.max_frame_age
        ):
            raise ValueError('DYNAMIC CLOSE TARGET LOST')
        # 只用闭合结束之后曝光且本次成功关联的新图作完成依据。
        # 当前夹爪无接触传感器：这里只确认视觉对中，不声称检测到了夹持力。
        tool = self.geometry.tool(pose)[:3, 3]
        if (
            getattr(self, 'close_confirmation', False)
            and self.close_accepted
            and observed
            and self.tracker.stamp >= self.close_accepted_at + self.limits.close_seconds
            and np.linalg.norm(self.tracker.predict(now) - tool[:2])
            <= self.limits.capture_error
            and abs(tool[2] - self.close_grasp_z) <= self.limits.height_tolerance
        ):
            self.port.write(
                packet(session, seq, 4, pose, (now - self.tracker.stamp) * 1000, 0)
            )
            self.last_decision = dict(phase='close_visual_confirmed')
            return
        future = self.intercept_xy(pose, now)
        goal = self.geometry.inverse(future, self.close_grasp_z, pose[2])
        if not self.geometry.corridor(pose, goal):
            raise ValueError('DYNAMIC CLOSE FOLLOW LIMIT')
        # 合法目标较远时按MCU原短程范围逐包追赶，不放大速度或关节边界。
        # 所有轴共用比例，保持朝向目标的关节空间方向；不能独立裁剪扭曲路径。
        delta = goal - pose
        fraction = 1.0 / max(1.0, float(np.max(np.abs(delta) / [8.0, 1.5, 3.0])))
        goal = pose + delta * fraction
        self.last_decision = dict(
            phase='closing_follow',
            target_age_ms=(now - self.tracker.stamp) * 1000,
            bounded_step=fraction < 1.0,
            goal=goal.tolist(),
        )
        self.port.write(
            packet(session, seq, 1, goal, (now - self.tracker.stamp) * 1000, 0)
        )
        self.last_goal = goal.copy()

    def advance_indexed_descent(self, session, sequence, now):
        if (
            self.indexed.fixed_near_pick
            and not self.closing
            and not self.black_descent_committed()
        ):
            # 两帧之间先保持当前位置；观测过期则取消下降并抬回高位。
            if (
                self.indexed.tracking_stamp is not None
                and 0 <= now - self.indexed.tracking_stamp <= self.limits.max_frame_age
            ):
                action, goal = 1, self.indexed.execution_pose(self.indexed_pose)
            else:
                action, goal = self.indexed.retreat(self.indexed_pose)
            self.port.write(packet(session, sequence, action, goal))
            self.last_goal = goal.copy()
            return
        if (
            not self.closing
            and not self.black_descent_committed()
            and self.indexed.direct_tracking_lost(now)
        ):
            action, goal = self.indexed.retreat(self.indexed_pose)
            self.port.write(packet(session, sequence, action, goal))
            self.last_goal = goal.copy()
            return
        if self.closing:
            if self.close_accepted:
                # 闭爪过程丢帧时只保持当前轴位置，给主控留足实际闭合时间。
                pose = self.indexed.execution_pose(self.indexed_pose)
                self.port.write(packet(session, sequence, 1, pose))
            return
        self.indexed.hold_direct_descent()
        last_goal = getattr(self, 'last_goal', None)
        goal = self.indexed.continue_direct_descent(self.indexed_pose, last_goal)
        depth = self.indexed.g.c['home_grip_z_mm'] - self.indexed.direct_grasp_z
        if (
            not self.indexed.full_descent
            and last_goal is not None
            and (
                goal[1] <= last_goal[1]
                or (goal[1] < depth and goal[1] - last_goal[1] < 1.0)
            )
        ):
            return  # 让已有目标继续执行，不因一次丢帧重复发送或回拉。
        # 这是锁定高度的续行，未消费图像，不更新图像时间或对中证据。
        action = 6 if self.indexed.full_descent else 1
        if (
            action == 6
            and self.indexed.cadence.enabled
            and not self.black_descent_committed()
        ):
            self.port.write(
                packet(
                    session,
                    sequence,
                    8,
                    goal,
                    close_ms=self.indexed.cadence.wire_window(now),
                )
            )
        else:
            self.port.write(packet(session, sequence, action, goal))
        self.last_goal = goal.copy()
        if now - self.last_report >= 0.5:
            print(
                'DYNAMIC DESCENT CONTINUE seq=%d lift_mm=%.2f goal_mm=%.2f'
                % (sequence, self.indexed_pose[1], goal[1]),
                flush=True,
            )
            self.last_report = now

    def expire_indexed_probe(self, now, pose):
        if self.indexed is None or not self.indexed.expire_probe_without_frame(
            now, pose, self.closing
        ):
            return False
        # 丢弃旧探查目标，不能由hold的handoff分支重新发出。
        self.indexed_handoff_goal = None
        self.indexed_handoff_deadline = None
        self.last_goal = None
        self.indexed_goal_stamp = None
        self.switch_indexed_exposure(True)
        print(
            'DYNAMIC PROBE EXPIRED: returning to overview after stale inference',
            flush=True,
        )
        return True

    def hold(self, session, sequence):
        if (
            getattr(self, 'indexed', None) is not None
            and getattr(self, 'indexed_pose', None) is not None
        ):
            self.expire_indexed_probe(time.monotonic(), self.indexed_pose)
            if self.keep_indexed_handoff(session, sequence, time.monotonic()):
                return
            if self.indexed.direct_descent_active:
                self.advance_indexed_descent(session, sequence, time.monotonic())
                return
            stamp = self.indexed.tracking_stamp
            if (
                self.indexed.anchor is not None
                and stamp is not None
                and 0 <= time.monotonic() - stamp <= self.limits.max_frame_age
            ):
                # 只是没有可配对的新帧，允许上一条有限指令执行完；不刷新看门狗，
                # 真正的目标偏移仍由新鲜图进入step后判断。
                return
            # 高位等待首帧/姿态配对时只保持，不发送无意义的抬升重搜。
            # 已下降或正在闭爪仍必须走恢复分支，不能把丢图当作夹取完成。
            if not self.closing and self.indexed_pose[1] <= self.indexed.safe + 0.05:
                goal = getattr(self, 'last_goal', None)
                stamp = getattr(self, 'indexed_goal_stamp', None)
                # 缺一张可配对的新图不等于丢失目标。让驱动完成已经接受的有限
                # 高位目标，不发停止、回拉或新目标，也不刷新图像/MCU看门狗。
                # 下降和闭爪不走这个分支；超过300ms预算仍停止并重建观察。
                if (
                    stamp is not None
                    and goal is not None
                    and goal[1] <= self.indexed.safe
                    and 0 <= time.monotonic() - stamp <= self.limits.max_frame_age
                ):
                    return
                if self.indexed.locked is not None:
                    self.indexed.begin_reacquire(time.monotonic())
                self.indexed.reset_observation()
                self.stable_since = None
                self.last_goal = None
                self.port.write(packet(session, sequence, 0))
                return
            action, goal = self.indexed.retreat(self.indexed_pose)
            print('DYNAMIC RETREAT frame_unavailable seq=%d' % sequence, flush=True)
            self.port.write(packet(session, sequence, action, goal))
            self.closing = False
            self.close_accepted = False
            return
        self.stable_since = None
        self.last_goal = None
        self.port.write(packet(session, sequence, 0))

    def estimate_tool_xy(self, tool, velocity, age):
        """反馈间隙的有限外推，不把上一段速度延长到已发送目标之外。

        这是名义估计，不声称驱动已执行目标；无已知目标时直接使用反馈。
        连续模式使用该估计，旧配置保持原行为便于独立对照。
        """
        if not self.continuous or not self.settings.get(
            'bounded_tool_prediction', False
        ):
            return tool[:2] + velocity * max(0, age)
        goal = getattr(self, 'last_goal', None)
        if goal is None:
            return tool[:2].copy()
        remaining = self.geometry.tool(goal)[:2, 3] - tool[:2]
        delta = velocity * max(0, age)
        return tool[:2] + np.clip(
            delta, np.minimum(remaining, 0), np.maximum(remaining, 0)
        )

    def intercept_xy(self, pose, now, closing_seconds=0):
        """有限角速度的短时截获；400°/s为固件指令上限，不代表负载实测速度。

        迭代估算转到运动目标所需时间，和传输、闭口时间相加；没有把转盘
        绕盘心的角速度直接当成机械臂角速度。超出Tracker时域仍拒绝外推。
        """
        lead = self.settings['command_latency_seconds']
        rolling = self.settings.get('rolling_follow') if self.continuous else None
        if rolling:
            if rolling.get('validated') is not True:
                raise ValueError('ROLLING FOLLOW NEED CAL')
            # 目标被保持到下一包，不只瞄准包刚生效的瞬间。
            lead += float(rolling['period_seconds']) / 2
        travel = 0.0
        for _ in range(3):
            point = self.tracker.predict(now + lead + travel + closing_seconds)
            angle = self.geometry.inverse(point, self.material['grasp_z_mm'], pose[2])[
                2
            ]
            travel = abs(angle - pose[2]) / 400.0
        return self.tracker.predict(now + lead + travel + closing_seconds)

    def lane_move(self, session, seq, pose, now, stamp, candidate=None):
        old_phase = self.lane.phase
        goal = self.lane.step(pose, now, candidate)
        if self.lane.phase != old_phase:
            print(
                'DYNAMIC lane=%s reason=%s' % (self.lane.phase, self.lane.reason),
                flush=True,
            )
        if goal is None:
            return False
        self.stable_since = None
        self.last_pose = None
        # 只清除已过时的运动估计；会话所需颜色不变。越界后的入口等待由lane
        # 保留，不能保留一整圈旧速度冒充新鲜观测，目标回来仍需新图重新锁定。
        self.tracker.reset()
        if not self.geometry.corridor(pose, goal):
            raise ValueError('CAPTURE LANE RETURN LIMIT')
        goal = pose + np.clip(goal - pose, [-24, -10, -10], [24, 10, 10])
        self.port.write(packet(session, seq, 1, goal, (now - stamp) * 1000, 0))
        self.last_goal = goal.copy()
        return True

    def command(self, session, seq, pose, feedback_time, image_stamp):
        now = time.monotonic()  # 检测耗时纳入图像年龄，禁止以处理结束时间刷新旧观测。
        if now - image_stamp > self.limits.max_frame_age:
            self.hold(session, seq)
            return
        current = self.tracker.predict(now)
        tool = self.geometry.tool(pose)[:3, 3]
        velocity = np.zeros(2)
        dt = 0.04
        if self.last_pose is not None:
            old_time, old_tool = self.last_pose
            dt = feedback_time - old_time
            if dt <= 0 or dt > 0.12:
                self.hold(session, seq)
                self.last_pose = (feedback_time, tool)
                return
            velocity = (tool[:2] - old_tool[:2]) / dt
        self.last_pose = (feedback_time, tool)
        xy = self.estimate_tool_xy(tool, velocity, now - feedback_time)
        aligned = np.linalg.norm(current - xy) <= self.limits.capture_error
        matched = (
            np.linalg.norm(self.tracker.velocity - velocity)
            <= self.limits.capture_relative_speed
        )
        if aligned and matched:
            if self.stable_since is None:
                self.stable_since = now
        else:
            self.stable_since = None
        stable = (
            aligned
            if self.continuous
            else (
                self.stable_since is not None
                and now - self.stable_since >= self.limits.stable_seconds
            )
        )
        parallel_clear = self.continuous and descent_clear(
            self.settings.get('parallel_descent'),
            current - xy,
            self.tracker.velocity - velocity,
            self.settings['command_latency_seconds'] + min(max(dt, 0), 0.08),
        )
        # 开爪可在经过验证的入口余量内追踪下降；闭合仍要求原capture_error。
        # 禁止把较宽入口余量用于闭口或抓取成功判断。
        floor = self.material['grasp_z_mm'] + (
            0 if stable or parallel_clear else self.limits.approach_clearance
        )
        z = tool[2]
        recovering = (
            not (stable or parallel_clear) and z < floor - self.limits.height_tolerance
        )
        if recovering:
            # 低位失配先竖直退回净空，不能贴着相邻物块横扫追赶。
            z = min(floor, z + self.limits.descent_rate * min(dt, 0.08))
        elif np.linalg.norm(current - xy) <= self.limits.approach_error:
            descent_origin = z
            if self.continuous and self.settings.get('pipelined_descent', False):
                previous_goal = getattr(self, 'last_goal', None)
                if previous_goal is not None:
                    # 反馈可能尚未反映上一条下降命令。继续推进已发出的下降
                    # 轨迹，避免每次都从旧反馈重新走同一小步、实际速度减半。
                    # 后面的关节步长仍限于反馈附近10mm；不无限累积欠行程。
                    planned_z = self.geometry.tool(previous_goal)[2, 3]
                    descent_origin = min(z, max(floor, planned_z))
            z = min(
                z, max(floor, descent_origin - self.limits.descent_rate * min(dt, 0.08))
            )
        lead = self.settings['command_latency_seconds']
        close = (
            stable
            and abs(tool[2] - self.material['grasp_z_mm'])
            <= self.limits.height_tolerance
        )
        self.last_decision = dict(
            parallel_descent_clear=bool(parallel_clear),
            error_mm=float(np.linalg.norm(current - xy)),
            aligned=bool(aligned),
            height_mm=float(tool[2]),
            close_requested=bool(close),
            rejection=None,
        )
        self.last_decision.update(
            slow_count=self.tracker.slow_count,
            stop_earliest=self.tracker.stop_earliest,
            target_speed=float(np.linalg.norm(self.tracker.velocity)),
        )
        rolling = self.settings.get('rolling_follow') if self.continuous else None
        if close and rolling and rolling.get('minimum_dwell_seconds') is not None:
            finish = (
                now
                + lead
                + self.limits.close_seconds
                + float(rolling['period_seconds'])
            )
            if not self.tracker.closure_window_safe(
                finish, rolling['minimum_dwell_seconds']
            ):
                close = False
                self.last_decision['rejection'] = 'restart_window'
        future = self.intercept_xy(
            pose, now, self.limits.close_seconds if close and not rolling else 0
        )
        if recovering:
            future = tool[:2]
            if (
                self.settings.get('pipelined_descent', False)
                and getattr(self, 'last_goal', None) is not None
            ):
                # 低位退让只抬升，保留已下发的水平终点。用延迟反馈坐标
                # 重新下发“保持”会把正在跟随的机构往回拉，形成反复回摆。
                future = self.geometry.tool(self.last_goal)[:2, 3]
        goal = self.geometry.inverse(future, z, pose[2])
        # 每包小步更新，始终保留三轴同时运动；极端跳变先保持。
        if not self.geometry.corridor(pose, goal):
            if self.lane is not None:
                self.lane.recover('inverse target outside joint box')
                self.lane_move(session, seq, pose, now, image_stamp)
                return
            self.hold(session, seq)
            return
        if not close:
            goal = pose + np.clip(goal - pose, [-24, -10, -10], [24, 10, 10])
        if close and (abs(goal[0] - pose[0]) > 8 or abs(goal[2] - pose[2]) > 3):
            self.last_decision['rejection'] = 'close_short_step'
            close = False  # 截获距离超过MCU短程范围，继续跟随，不能冲过去夹。
            goal = self.geometry.inverse(self.tracker.predict(now + lead), z, pose[2])
        closure = self.settings.get('closure_geometry')
        if close and closure:
            if closure.get('validated') is not True:
                raise ValueError('CLOSURE NEED CAL')
            path_clear = (
                rolling_closure_path_clear(
                    self.geometry,
                    pose,
                    self.tracker,
                    now + lead,
                    self.limits.close_seconds,
                    float(rolling['period_seconds']),
                    closure['material_radius_mm'],
                    closure['open_radius_mm'],
                    closure['center_tolerance_mm'],
                    rolling['axis_rates'],
                )
                if rolling
                else closure_path_clear(
                    self.geometry,
                    pose,
                    goal,
                    self.tracker,
                    now + lead,
                    self.limits.close_seconds,
                    closure['material_radius_mm'],
                    closure['open_radius_mm'],
                    closure['center_tolerance_mm'],
                )
            )
            if not path_clear:
                close = False
                self.last_decision['rejection'] = 'closure_path'
                # 闭口路径不满足时继续跟随，不执行截获闭爪。
                goal = self.geometry.inverse(
                    self.tracker.predict(now + lead), z, pose[2]
                )
                goal = pose + np.clip(goal - pose, [-24, -10, -10], [24, 10, 10])
        command = packet(
            session,
            seq,
            2 if close else 1,
            goal,
            (now - image_stamp) * 1000,
            self.limits.close_seconds * 1000,
        )
        self.port.write(command)
        self.last_goal = goal.copy()
        if close:
            self.close_packet = command
            self.close_sequence = seq
            self.close_sent_at = now
            self.close_accepted = self.close_retried = False
            self.close_grasp_z = self.material['grasp_z_mm']
        if close or now - getattr(self, 'last_report', 0) >= 0.25:
            print(
                'DYNAMIC session=%d seq=%d phase=%s age_ms=%.1f error_mm=%.2f relative_mm_s=%.2f pose=%s goal=%s yaw=pwm_estimated'
                % (
                    session,
                    seq,
                    'close' if close else 'follow-descend',
                    (now - image_stamp) * 1000,
                    np.linalg.norm(current - xy),
                    np.linalg.norm(self.tracker.velocity - velocity),
                    pose.tolist(),
                    goal.tolist(),
                ),
                flush=True,
            )
            self.last_report = now
        self.closing = close
