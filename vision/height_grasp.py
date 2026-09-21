"""Fixed-camera ray/parallel-plane mapping and polar slide inverse kinematics."""
import math
import cv2
import numpy as np


def calibrate(data):
    """Corners TL,TR,BR,BL in body coordinates; z=0 ground, mm."""
    c = dict(data)
    corners = np.asarray(c['corners_xy_mm'], dtype=float)
    pixels = np.asarray(c.get('corners_uv', [[2,0],[637,0],[637,479],[2,479]]), dtype=float)
    if corners.shape != (4,2) or pixels.shape != (4,2):
        raise ValueError('四角必须按左上、右上、右下、左下填写二维坐标')
    if not np.isfinite(corners).all() or not np.isfinite(pixels).all():
        raise ValueError('四角坐标必须有限')
    for p in (corners,pixels):
        if not cv2.isContourConvex(p.astype(np.float32)) or abs(cv2.contourArea(p.astype(np.float32))) < 1:
            raise ValueError('四角不能共线、交叉或重复')
    if np.any(pixels < 0) or np.any(pixels > [639,479]):
        raise ValueError('角点必须来自640×480有效画面')
    keys = ('camera_x_mm','camera_y_mm','camera_height_mm','target_height_mm',
            'pivot_x_mm','pivot_y_mm','reach_offset_mm','reach_per_push',
            'yaw_center_deg','yaw_sign','lift_zero_height_mm','lift_per_mm',
            'push_min_mm','push_max_mm','yaw_min_deg','yaw_max_deg')
    for key in keys:
        value=c[key]
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
            raise ValueError(key+'必须是有限数值')
    if not 0 <= c['target_height_mm'] < c['camera_height_mm'] or c['reach_per_push'] <= 0 or c['lift_per_mm'] <= 0 or c['yaw_sign'] not in (-1,1):
        raise ValueError('相机/目标高度、机械比例或旋转方向无效')
    if not -122 <= c['push_min_mm'] < c['push_max_mm'] <= 65 or not 0 <= c['yaw_min_deg'] < c['yaw_max_deg'] <= 270:
        raise ValueError('机械范围超出当前驱动允许范围')
    h=cv2.getPerspectiveTransform(pixels.astype(np.float32), corners.astype(np.float32))
    if not np.isfinite(h).all() or np.linalg.matrix_rank(h)<3:
        raise ValueError('四角映射无效')
    c.update(corners_uv=pixels.tolist(), ground_h=h.tolist())
    return c


def solve(c, u, v, height=None):
    if not all(math.isfinite(x) for x in (u,v)):
        raise ValueError('目标像素无效')
    if c.get('pixel_input') == 'undistorted':
        matrix=np.asarray(c['camera_matrix'],dtype=float)
        distortion=np.asarray(c['distortion'],dtype=float)
        point=cv2.undistortPoints(np.array([[[u,v]]],dtype=float),matrix,distortion,P=matrix)[0,0]
        u,v=float(point[0]),float(point[1])
    if cv2.pointPolygonTest(np.asarray(c['corners_uv'],np.float32),(float(u),float(v)),False)<0:
        raise ValueError('目标超出有效画面')
    z=c['target_height_mm'] if height is None else height
    if not math.isfinite(z) or not 0 <= z < c['camera_height_mm']:
        raise ValueError('目标高度必须低于摄像头')
    p=np.asarray(c['ground_h']) @ [u,v,1]
    if abs(p[2])<1e-9: raise ValueError('映射奇点')
    center=np.array([c['camera_x_mm'],c['camera_y_mm']])
    xy=center+(p[:2]/p[2]-center)*(c['camera_height_mm']-z)/c['camera_height_mm']
    x,y=xy-[c['pivot_x_mm'],c['pivot_y_mm']]
    if y<=0: raise ValueError('目标不在原料前方抓取区域')
    push=(math.hypot(x,y)-c['reach_offset_mm'])/c['reach_per_push']
    yaw=c['yaw_center_deg']+c['yaw_sign']*math.degrees(math.atan2(x,y))
    lift=(c['lift_zero_height_mm']-z)*c['lift_per_mm']
    if not c['push_min_mm']<=push<=c['push_max_mm'] or not c['yaw_min_deg']<=yaw<=c['yaw_max_deg'] or not 0<=lift<=135:
        raise ValueError('目标超出机械臂可达范围，拒绝夹取')
    return dict(x_mm=float(xy[0]),y_mm=float(xy[1]),push_mm=push,yaw_deg=yaw,lift_mm=lift)


def header(c):
    c=calibrate(c)
    rows=['#ifndef RAW_HEIGHT_CONFIG_H','#define RAW_HEIGHT_CONFIG_H',
          '#define RAW_HEIGHT_CALIBRATED 1',
          'static const float raw_ground_h[9] = {'+','.join('%.9ef'%x for x in np.asarray(c['ground_h']).flat)+'};']
    for key in ('camera_x_mm','camera_y_mm','camera_height_mm','target_height_mm','pivot_x_mm','pivot_y_mm','reach_offset_mm','reach_per_push','yaw_center_deg','yaw_sign','lift_zero_height_mm','lift_per_mm','push_min_mm','push_max_mm','yaw_min_deg','yaw_max_deg'):
        rows.append('#define RH_%s %.9ef'%(key.upper(),c[key]))
    rows.append('static const float raw_corner_uv[8] = {'+','.join('%.9ef'%x for x in np.asarray(c['corners_uv']).flat)+'};')
    return '\n'.join(rows+['#endif',''])
