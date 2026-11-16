"""三圆相机仅随回转：保持车载盘取料角，升降/前推不改变相机外参。"""
import json
import math
import os
from pathlib import Path
import numpy as np


def load_held_station(yaw, path=None, allow_manual=False):
    location = path or os.getenv('SWUST_HELD_STATION_CONFIG', str(Path(__file__).with_name('held_station_calibration.json')))
    data = json.loads(Path(location).read_text(encoding='utf-8'))
    # 人工接受只允许显式纯运动试用入口；正式加载仍要求独立验收。
    manual = (allow_manual and data.get('acceptance') == 'manual_unvalidated'
              and data.get('scope') == 'motion_only_station'
              and data.get('validated') is False
              and data.get('body_mapping_validated') is False)
    if data.get('mount_revision') != 'guide-forward-25-v1' or (data.get('validated') is not True and not manual):
        raise ValueError('HELD NEED CAL')
    if data.get('camera_role') != 'station' or data.get('camera_moves_with') != ['yaw']:
        raise ValueError('HELD CAMERA ROLE')
    if not math.isfinite(yaw) or abs(yaw-float(data['pickup_yaw_deg'])) > .3:
        raise ValueError('HELD YAW CAL')
    target = np.asarray(data['target'], float)
    matrix = np.asarray(data['camera']['camera_matrix'], float)
    distortion = np.asarray(data['camera']['distortion'], float)
    if target.shape != (2,) or not np.isfinite(target).all() or not np.all((target >= 0) & (target <= [639, 479])):
        raise ValueError('HELD TARGET')
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all() or matrix[0, 0] <= 0 or matrix[1, 1] <= 0 or not np.isfinite(distortion).all():
        raise ValueError('HELD LENS CAL')
    mapping = np.asarray(data['camera']['body_mm_from_working_pixel'], float)
    if (data.get('body_mapping_validated') is not True and not manual) or mapping.shape != (2, 2) or not np.isfinite(mapping).all() or np.linalg.cond(mapping) > 100:
        raise ValueError('HELD BODY MAPPING')
    if data.get('sensor_size') != [1920, 1080]:
        raise ValueError('HELD SENSOR CAL')
    return data


def held_line_deviation_deg(angles, camera):
    """三圆连线相对车身前后轴的夹角，朝车身横向坐标正向为正。

    连线没有首尾，按180度周期合成各帧角度。标定矩阵同时补偿固定安装偏角。
    """
    try:
        angle = np.asarray(angles, dtype=float)
        matrix = np.asarray(camera['body_mm_from_working_pixel'], dtype=float)
        if angle.ndim != 1 or not angle.size or not np.isfinite(angle).all() or matrix.shape != (2, 2):
            return None
        radians = np.deg2rad(angle)
        forward, lateral = matrix @ np.vstack((np.cos(radians), np.sin(radians)))
        directions = np.arctan2(lateral, forward)
        mean = np.exp(2j * directions).mean()
        if np.isfinite(mean) and abs(mean) > 1e-8:
            return round((np.rad2deg(np.angle(mean)) * .5 + 90.) % 180. - 90., 2)
    except (KeyError, TypeError, ValueError):
        pass
    return None


def held_metric_packet(center, target, camera, fine, metric_tenths=False):
    """把实测像素误差变成前后/横向毫米，再编码成原主控可解的虚拟像素。
    矩阵两行分别为前后、横向修正毫米；包含负号、交叉项和相机固定歪角。
    该换算不指挥车头旋转。精定位是3264x2464原图裁剪，先换回工作图像素。
    """
    # 1080p中心裁剪：工作图u=0对应原图裁剪起点240；使用本次实测目标。
    native_target = (np.asarray(target, float) + .5) * 2.25 - .5 + [240., 0.]
    error = np.asarray(center, float) - (native_target if fine else np.asarray(target, float))
    if fine:
        error *= [1/2.25, 1/2.25]
    motion = np.asarray(camera['body_mm_from_working_pixel'], float).dot(error)
    if not np.isfinite(motion).all():
        raise ValueError('HELD CORRECTION RANGE')
    scales = np.array([1.1805555*636/3264, 1.1805555*480/2464]) if fine else np.array([1.1805555]*2)
    origin = np.array([955., 519.]) if fine else np.array([316., 238.])
    # 仅在主控显式协商 D 后使用 0.1 mm 协议；旧握手保持虚拟像素兼容。
    if metric_tenths:
        scales = np.array([.1, .1])
        origin = np.array([5000., 5000.])
    encoded = np.rint(origin+motion/scales).astype(int)
    if not np.isfinite(motion).all() or np.any(encoded < 0) or np.any(encoded > 9999):
        raise ValueError('HELD CORRECTION RANGE')
    return ('%04d%04d2B+0000' if metric_tenths else '%04d%04d2A+0000') % tuple(encoded)
