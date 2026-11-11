"""将已保存的毫米点阵转换为运行几何；只计算，不连接串口或相机。

纸面X朝右、Y朝前时，夹爪局部X(前推) = 纸Y，局部Y(左) = -纸X。
多高度点合并解相机相对夹爪的刚体变换，复用运行端的旋转/升降/前推反解。
保留独立验收点，不用缺报告的分组训练，不把全画面外推宣称为实测精度。
"""
import copy
import hashlib
import json
import cv2
import numpy as np
from gripper_local_calibration import fit_plane, project


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def build(store, profile, *, paper_z_mm, home_grip_z_mm,
          camera_above_grip_mm, board_to_tool):
    axes = np.asarray(board_to_tool, float)
    if (axes.shape != (2, 2) or not np.isfinite(axes).all()
            or not np.allclose(axes.T @ axes, np.eye(2), atol=1e-6)
            or np.linalg.det(axes) < .999):
        raise ValueError('纸面到夹爪方向必须是已确认的二维旋转')
    if not np.isfinite([paper_z_mm, home_grip_z_mm, camera_above_grip_mm]).all():
        raise ValueError('高度必须有限')
    k = np.asarray(profile['lens']['matrix'], float)
    if k.shape != (3, 3) or not np.isfinite(k).all():
        raise ValueError('镜头内参无效')
    context = digest({key: profile.get(key) for key in ('lens', 'size', 'device_binding')})
    train, valid, layers, skipped = [], [], [], []
    for name, group in store['groups'].items():
        if group['context'] != context:
            raise ValueError('点阵与当前镜头/设备不一致：'+name)
        if not group.get('report'):
            skipped.append(name)
            continue
        report = fit_plane(group)
        if not report['passed']:
            raise ValueError('点阵重算失败：'+name)
        lift = float(group['base']['pose'][1])
        z = float(paper_z_mm-home_grip_z_mm+lift)
        center = project(report['pixel_to_board'], group['center_uv'])
        for point in group['points']:
            xyz = np.r_[axes @ (np.asarray(point['xy_mm'])-center), z]
            (valid if point['validation'] else train).append((xyz, point['uv'], name))
        width, height = profile['size']
        corners = [[0, 0], [width-1, 0], [width-1, height-1], [0, height-1]]
        denominators = [np.asarray(report['pixel_to_board'])[2] @ np.r_[p, 1.] for p in corners]
        if min(denominators)*max(denominators) <= 0:
            raise ValueError('全画面外推跨过单应矩阵奇点：'+name)
        layers.append(dict(name=name, plane_tool_z_mm=z, report=report,
                           full_frame_corners_uv=corners,
                           full_frame_offsets_tool_mm=[(axes @ (project(report['pixel_to_board'], p)-center)).tolist()
                                                       for p in corners]))
    if len(layers) < 2 or np.ptp([r['plane_tool_z_mm'] for r in layers]) < 5:
        raise ValueError('至少需要两组相隔5mm的有效高度')
    obj = np.asarray([r[0] for r in train], float)
    uv = np.asarray([r[1] for r in train], float)
    # 点阵点击来自去畸变图，不能再次传镜头畸变系数给PnP。
    ok, rv, tv = cv2.solvePnP(obj, uv, k, None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError('点阵相机姿态求解失败')
    rotation = cv2.Rodrigues(rv)[0]
    transform = np.eye(4)
    transform[:3, :3] = rotation.T
    transform[:3, 3] = -rotation.T @ tv.ravel()
    if np.any((rotation @ obj.T+tv)[2] <= 0):
        raise ValueError('解算点位于相机后方')
    def errors(rows):
        values = []
        for xyz, pixel, name in rows:
            ray = transform[:3, :3] @ np.linalg.solve(k, np.r_[pixel, 1.])
            if abs(ray[2]) < 1e-9:
                raise ValueError('射线与纸面平行')
            p = transform[:3, 3]+ray*((xyz[2]-transform[2, 3])/ray[2])
            values.append(dict(group=name, error_mm=float(np.linalg.norm(p[:2]-xyz[:2]))))
        return values
    training, validation = errors(train), errors(valid)
    max_error = max(r['error_mm'] for r in training+validation)
    height_error = float(abs(transform[2, 3]-camera_above_grip_mm))
    return dict(schema=1, method='dot_grid_rigid',
                camera_matrix=k.tolist(), distortion=profile['lens']['distortion'],
                image_size=profile['size'], device_binding=profile['device_binding'],
                tool_from_camera=transform.tolist(),
                training_errors=training, validation_errors=validation,
                fit_passed=max_error <= 2, max_error_mm=max_error,
                measured_camera_above_grip_mm=camera_above_grip_mm,
                camera_height_difference_mm=height_error,
                # 5mm仅为粗测高度一致性门槛，非抓取精度；不自动通过实车验收。
                height_consistent=height_error <= 5,
                runtime_accepted=False, source_sha256=digest(store),
                lens_context=context, layers=layers, skipped_groups=skipped,
                full_frame_extrapolated=True,
                note='全画面可投影，训练凸包外和标定高度以外属于未验收外推')


def merge_runtime(config, report, calibration_trial=False):
    """运行端与电脑端共用；不覆盖时序、碰撞、试抓验收或机械几何。"""
    trial = (calibration_trial and config.get('calibration_trial') is True
             and report.get('trial_height_override') is True)
    if (report.get('schema') != 1 or report.get('method') != 'dot_grid_rigid'
            or report.get('fit_passed') is not True
            or (not trial and (report.get('runtime_accepted') is not True
                              or report.get('height_consistent') is not True))):
        raise ValueError('DOT MAPPING NOT ACCEPTED: inspect fit and measured height')
    if (config.get('image_size') != report['image_size']
            or config.get('device_binding') != report['device_binding']):
        raise ValueError('DOT CAMERA BINDING MISMATCH')
    result = copy.deepcopy(config)
    for key in ('camera_matrix', 'distortion', 'tool_from_camera'):
        result[key] = copy.deepcopy(report[key])
    result['hand_eye_validated'] = True
    result['dot_mapping_evidence'] = copy.deepcopy(report)
    return result
