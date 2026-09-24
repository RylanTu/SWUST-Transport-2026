"""Fixed-camera ray/parallel-plane mapping and polar slide inverse kinematics."""
import math
import cv2
import numpy as np


def polar_inverse(x_mm, y_mm, geometry):
    """Inverse geometry of a rotating arm with a radial linear slide."""
    dx=float(x_mm)-geometry['pivot_x_mm']
    dy=float(y_mm)-geometry['pivot_y_mm']
    if dy<=0: raise ValueError('目标不在旋转轴前方的抓取区域')
    radius=math.hypot(dx,dy)
    push=(radius-geometry['reach_offset_mm'])/geometry['reach_per_push']
    yaw=(geometry['yaw_center_deg']+
         geometry['yaw_sign']*math.degrees(math.atan2(dx,dy)))%360.0
    return dict(relative_x_mm=float(dx),relative_y_mm=float(dy),radius_mm=float(radius),
                push_mm=float(push),yaw_deg=float(yaw))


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
    if 'sampled_pixel_hull' in c:
        hull=np.asarray(c['sampled_pixel_hull'],dtype=float)
        if (hull.ndim!=2 or hull.shape[1]!=2 or len(hull)<3 or
                not np.isfinite(hull).all() or np.any(hull<0) or
                np.any(hull>[639,479]) or not cv2.isContourConvex(hull.astype(np.float32))):
            raise ValueError('标定覆盖范围无效')
    keys = ('camera_x_mm','camera_y_mm','camera_height_mm','target_height_mm',
            'pivot_x_mm','pivot_y_mm','reach_offset_mm','reach_per_push',
            'yaw_center_deg','yaw_sign',
            'push_min_mm','push_max_mm','yaw_min_deg','yaw_max_deg')
    for key in keys:
        value=c[key]
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
            raise ValueError(key+'必须是有限数值')
    if 'grasp_lift_mm' in c:
        lift=c['grasp_lift_mm']
        if isinstance(lift,bool) or not isinstance(lift,(int,float)) or not math.isfinite(lift) or not 0<=lift<=135:
            raise ValueError('原料区固定下降量必须在0至135mm之间')
    else:
        for key in ('lift_zero_height_mm','lift_per_mm'):
            value=c[key]
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
                raise ValueError(key+'必须是有限数值')
        if c['lift_per_mm']<=0: raise ValueError('升降比例必须为正数')
    if not 0 <= c['target_height_mm'] < c['camera_height_mm'] or c['reach_per_push'] <= 0 or c['yaw_sign'] not in (-1,1):
        raise ValueError('相机/目标高度、机械比例或旋转方向无效')
    if not c['push_min_mm'] < c['push_max_mm'] or not c['yaw_min_deg'] < c['yaw_max_deg']:
        raise ValueError('机械范围的最小值必须小于最大值')
    h=cv2.getPerspectiveTransform(pixels.astype(np.float32), corners.astype(np.float32))
    if not np.isfinite(h).all() or np.linalg.matrix_rank(h)<3:
        raise ValueError('四角映射无效')
    if c.get('mapping_source')=='measured_plane' and 'ground_h' in c:
        measured_h=np.asarray(c['ground_h'],dtype=float)
        if measured_h.shape!=(3,3) or not np.isfinite(measured_h).all() or np.linalg.matrix_rank(measured_h)<3:
            raise ValueError('实测平面映射无效')
        projected=cv2.perspectiveTransform(pixels.reshape(-1,1,2).astype(np.float64),measured_h).reshape(-1,2)
        if np.max(np.linalg.norm(projected-corners,axis=1))>0.1:
            raise ValueError('四角与实测平面映射不一致；请重新采用平面映射')
        h=measured_h
    c.update(corners_uv=pixels.tolist(), ground_h=h.tolist())
    return c


def solve(c, u, v, height=None, input_undistorted=False):
    if not all(math.isfinite(x) for x in (u,v)):
        raise ValueError('目标像素无效')
    if input_undistorted and c.get('pixel_input') != 'undistorted':
        raise ValueError('冻结图已去畸变，但夹取映射使用原始像素；请重新标定或关闭网页去畸变')
    if c.get('pixel_input') == 'undistorted' and not input_undistorted:
        matrix=np.asarray(c['camera_matrix'],dtype=float)
        distortion=np.asarray(c['distortion'],dtype=float)
        point=cv2.undistortPoints(np.array([[[u,v]]],dtype=float),matrix,distortion,P=matrix)[0,0]
        u,v=float(point[0]),float(point[1])
    hull=np.asarray(c.get('sampled_pixel_hull',c['corners_uv']),np.float32)
    if cv2.pointPolygonTest(hull,(float(u),float(v)),False)<0:
        raise ValueError('目标在标定点覆盖范围外；请将标定板移到该区域采集并验证')
    z=c['target_height_mm'] if height is None else height
    if not math.isfinite(z) or not 0 <= z < c['camera_height_mm']:
        raise ValueError('目标高度必须低于摄像头')
    p=np.asarray(c['ground_h']) @ [u,v,1]
    if abs(p[2])<1e-9: raise ValueError('映射奇点')
    center=np.array([c['camera_x_mm'],c['camera_y_mm']])
    xy=center+(p[:2]/p[2]-center)*(c['camera_height_mm']-z)/c['camera_height_mm']
    polar=polar_inverse(xy[0],xy[1],c)
    push=polar['push_mm'];yaw=polar['yaw_deg']
    lift=c['grasp_lift_mm'] if 'grasp_lift_mm' in c else (c['lift_zero_height_mm']-z)*c['lift_per_mm']
    violations=[]
    if not c['push_min_mm']<=push<=c['push_max_mm']:
        violations.append('推出%.1f不在[%s,%s]'%(push,c['push_min_mm'],c['push_max_mm']))
    if not c['yaw_min_deg']<=yaw<=c['yaw_max_deg']:
        violations.append('机械臂角度%.1f不在[%s,%s]'%(yaw,c['yaw_min_deg'],c['yaw_max_deg']))
    if not 0<=lift<=135:
        violations.append('升降%.1f不在[0,135]'%lift)
    if violations:
        raise ValueError('目标超出机械臂可达范围，拒绝夹取：'+'；'.join(violations))
    return dict(x_mm=float(xy[0]),y_mm=float(xy[1]),**polar,lift_mm=lift)


def header(c):
    c=calibrate(c)
    rows=['#ifndef RAW_HEIGHT_CONFIG_H','#define RAW_HEIGHT_CONFIG_H',
          '#define RAW_HEIGHT_CALIBRATED 1',
          'static const float raw_ground_h[9] = {'+','.join('%.9ef'%x for x in np.asarray(c['ground_h']).flat)+'};']
    for key in ('camera_x_mm','camera_y_mm','camera_height_mm','target_height_mm','pivot_x_mm','pivot_y_mm','reach_offset_mm','reach_per_push','yaw_center_deg','yaw_sign','lift_zero_height_mm','lift_per_mm','grasp_lift_mm','push_min_mm','push_max_mm','yaw_min_deg','yaw_max_deg'):
        if key not in c: continue
        rows.append('#define RH_%s %.9ef'%(key.upper(),c[key]))
    rows.append('static const float raw_corner_uv[8] = {'+','.join('%.9ef'%x for x in np.asarray(c['corners_uv']).flat)+'};')
    hull=np.asarray(c.get('sampled_pixel_hull',c['corners_uv']),dtype=float)
    rows.append('#define RAW_SAMPLED_HULL_POINTS %d'%len(hull))
    rows.append('static const float raw_sampled_hull_uv[%d] = {'%(2*len(hull))+','.join('%.9ef'%x for x in hull.flat)+'};')
    return '\n'.join(rows+['#endif',''])
