"""Persistent, hardware-free calibration workflow used by the web panel."""
import copy
import json
import math
from pathlib import Path
import threading
import cv2
import numpy as np
from plane_calibration import fit, project
from height_grasp import calibrate as calibrate_height, solve as solve_height, polar_inverse, PUSH_MAX_MM
from fiducial_calibration import (board_correspondences, calibrate_camera as calibrate_fiducial_camera,
                                  estimate_ground, fit_arm_xy, fit_lift)

MAX_BOARD_PLACEMENTS=12
POINTS_PER_BOARD=15
MAX_PLANE_POINTS=MAX_BOARD_PLACEMENTS*POINTS_PER_BOARD


def number(value,low=None,high=None):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
        raise ValueError('数值无效或超出范围')
    if low is not None and value<low or high is not None and value>high:
        raise ValueError('数值无效或超出范围')
    return float(value)


class Workflow:
    def __init__(self,path):
        self.path=Path(path)
        self.lock=threading.RLock()
        self.data=dict(points=[],plane=None,mechanical_points=[],mechanical=None,
                       origin_x_mm=0,origin_y_mm=0,height_mm=70,reference_confirmed=False,lens=None,
                       undistort=False,height_grasp=None,fiducial_ground=None,
                       arm_xy_samples=[],arm_xy_fit=None,lift_samples=[],lift_fit=None)
        self.samples=[]
        self.fiducial_samples=[]
        if self.path.exists():
            saved=json.loads(self.path.read_text(encoding='utf-8'))
            self.data.update({k:saved[k] for k in self.data if k in saved})

    def save(self):
        self.path.parent.mkdir(parents=True,exist_ok=True)
        temp=self.path.with_suffix('.tmp')
        temp.write_text(json.dumps(self.data,ensure_ascii=False,indent=2),encoding='utf-8')
        temp.replace(self.path)

    def snapshot(self):
        with self.lock:
            result=copy.deepcopy(self.data)
            result['lens_samples']=len(self.samples)
            result['fiducial_samples']=len(self.fiducial_samples)
            return result

    def _invalidate_measured_plane_grasp(self):
        if self.data['height_grasp'] and self.data['height_grasp'].get('mapping_source')=='measured_plane':
            self.data['height_grasp']=None

    def edit(self,op,data):
        with self.lock:
            if op=='height_grasp':
                if data['config'].get('mapping_source')=='measured_plane' and not self.data['plane']:
                    raise ValueError('实测平面点已变化，请重新拟合并采用地面映射')
                requested=dict(data['config'])
                requested.pop('fine_grasp_samples',None)
                requested.pop('material_center_samples',None)
                updated=calibrate_height(requested)
                old=self.data['height_grasp'] or {}
                geometry_keys=('ground_h','camera_x_mm','camera_y_mm','camera_height_mm',
                               'pivot_x_mm','pivot_y_mm','reach_offset_mm','reach_per_push',
                               'yaw_center_deg','yaw_sign','pixel_input','camera_matrix','distortion')
                if not any(updated.get(key)!=old.get(key) for key in geometry_keys):
                    updated['fine_grasp_samples']=copy.deepcopy(old.get('fine_grasp_samples',[]))
                if all(updated.get(key)==old.get(key) for key in
                       ('pixel_input','camera_matrix','distortion')):
                    updated['material_center_samples']=copy.deepcopy(old.get('material_center_samples',[]))
                self.data['height_grasp']=updated
            elif op=='point':
                index=data.get('index')
                if isinstance(index,bool) or not isinstance(index,int) or not 1<=index<=MAX_PLANE_POINTS:
                    raise ValueError('点号必须是1至%d'%MAX_PLANE_POINTS)
                grid_index=(index-1)%15
                offset_x=number(data.get('board_offset_x_mm',0))
                offset_y=number(data.get('board_offset_y_mm',0))
                role=data.get('role','train' if grid_index<10 else 'check')
                if role not in ('train','check'):
                    raise ValueError('请选择拟合点或独立验证点')
                row=dict(id='P%02d'%index,u=number(data.get('u'),0,639),v=number(data.get('v'),0,479),
                         x_mm=(grid_index%5)*40+offset_x,y_mm=(grid_index//5)*40+offset_y,
                         role=role,board_offset_x_mm=offset_x,board_offset_y_mm=offset_y)
                self.data['points']=[p for p in self.data['points'] if p['id']!=row['id']]+[row]
                self.data['points'].sort(key=lambda p:int(p['id'][1:]))
                self.data['plane']=None
                self.data['arm_xy_fit']=None
                self._invalidate_measured_plane_grasp()
            elif op=='clear_points':
                self.data.update(points=[],plane=None,arm_xy_fit=None)
                self._invalidate_measured_plane_grasp()
            elif op=='clear_board':
                board=data.get('board')
                if isinstance(board,bool) or not isinstance(board,int) or not 1<=board<=MAX_BOARD_PLACEMENTS:
                    raise ValueError('摆板次数必须为1至%d'%MAX_BOARD_PLACEMENTS)
                first=(board-1)*15+1
                ids={'P%02d'%i for i in range(first,first+15)}
                kept=[point for point in self.data['points'] if point['id'] not in ids]
                if len(kept)==len(self.data['points']):
                    raise ValueError('这次摆板没有已保存的点')
                self.data.update(points=kept,plane=None,arm_xy_fit=None)
                self._invalidate_measured_plane_grasp()
            elif op=='fit_plane':
                result=fit(self.data['points'])
                if result['metrics']['check']['max_mm']>10:
                    raise ValueError('独立验证最大误差%.2fmm超过10mm；检查采样和畸变'%result['metrics']['check']['max_mm'])
                result['undistort']=self.data['undistort']
                previous=self.data['plane']
                same_mapping=(previous is not None and
                              previous.get('undistort')==result['undistort'] and
                              np.allclose(previous['pixel_to_board_mm'],result['pixel_to_board_mm'],rtol=0,atol=1e-10) and
                              np.array_equal(previous['sampled_pixel_hull'],result['sampled_pixel_hull']))
                self.data['plane']=result
                if not same_mapping or (self.data['arm_xy_fit'] and self.data['arm_xy_fit'].get('mapping_source')!='measured_plane'):
                    self.data['arm_xy_fit']=None
                    self._invalidate_measured_plane_grasp()
                if (self.data['arm_xy_fit'] is None and len(self.data['arm_xy_samples'])>=6 and
                        self.data['reference_confirmed'] and abs(self.data['height_mm'])<=0.01):
                    try: self.fit_arm_xy()
                    except ValueError: pass
            elif op=='reference':
                values={k:number(data.get(k)) for k in ('origin_x_mm','origin_y_mm')}
                values['height_mm']=number(data.get('height_mm'))
                values['reference_confirmed']=True
                if any(self.data.get(k)!=v for k,v in values.items()):
                    self._invalidate_measured_plane_grasp()
                    self.data['arm_xy_fit']=None
                self.data.update(values)
                if (self.data['arm_xy_fit'] is None and self.data['plane'] and
                        len(self.data['arm_xy_samples'])>=6 and abs(self.data['height_mm'])<=0.01):
                    try: self.fit_arm_xy()
                    except ValueError: pass
            elif op=='mechanical_point':
                if data.get('role') not in ('train','check'): raise ValueError('选择拟合或验证点')
                if len(self.data['mechanical_points'])>=20: raise ValueError('最多20个机械采样点，请先清空')
                row=dict(push_mm=number(data.get('push_mm')),
                         distance_mm=number(data.get('distance_mm')),role=data['role'])
                self.data['mechanical_points'].append(row)
                self.data['mechanical']=None
            elif op=='clear_mechanical': self.data.update(mechanical_points=[],mechanical=None)
            elif op=='fit_mechanical':
                train=[p for p in self.data['mechanical_points'] if p['role']=='train']
                check=[p for p in self.data['mechanical_points'] if p['role']=='check']
                if len(train)<2 or not check: raise ValueError('至少2个不同前推量的拟合点和1个独立验证点')
                x=np.array([p['push_mm'] for p in train]);y=np.array([p['distance_mm'] for p in train])
                if x.max()-x.min()<5: raise ValueError('拟合前推跨度至少5mm')
                # Jetson ships NumPy 1.13, whose lstsq rejects rcond=None.
                a,b=np.linalg.lstsq(np.column_stack((x,np.ones(len(x)))),y,rcond=-1)[0]
                if a<=0: raise ValueError('前推比例必须为正数，请检查坐标方向')
                error=max(abs(a*p['push_mm']+b-p['distance_mm']) for p in check)
                if error>3: raise ValueError('机械独立验证误差%.2fmm超过3mm'%error)
                self.data['mechanical']=dict(scale=float(a),offset_mm=float(b),max_check_error_mm=float(error),
                                             measured_push_min=float(x.min()),measured_push_max=float(x.max()))
            elif op=='undistort':
                if not isinstance(data.get('enabled'),bool): raise ValueError('校正开关无效')
                if data['enabled'] and not self.data['lens']: raise ValueError('先完成镜头标定')
                if data['enabled']!=self.data['undistort']:
                    self.data.update(undistort=data['enabled'],points=[],plane=None,arm_xy_fit=None)
                    self._invalidate_measured_plane_grasp()
            elif op=='clear_lens':
                self.samples=[]
                self.fiducial_samples=[]
                self.data.update(lens=None,undistort=False,points=[],plane=None,
                                 fiducial_ground=None,height_grasp=None,
                                 arm_xy_samples=[],arm_xy_fit=None)
            elif op=='clear_arm_samples':
                self.data.update(arm_xy_samples=[],arm_xy_fit=None,lift_samples=[],lift_fit=None)
            else: raise ValueError('标定操作无效')
            self.save()

    def add_fine_grasp_sample(self,row,circle_row=None):
        """Persist the confirmed grip and its same-frame circle label together."""
        with self.lock:
            config=self.data['height_grasp']
            if not config: raise ValueError('夹取几何标定尚未保存')
            samples=list(config.get('fine_grasp_samples',[]))
            kept=[s for s in samples if math.hypot(s['predicted_x_mm']-row['predicted_x_mm'],
                  s['predicted_y_mm']-row['predicted_y_mm'])>8 or abs(s['height_mm']-row['height_mm'])>5]
            replaced_ids={s['id'] for s in samples if s not in kept and 'id' in s}
            samples=kept
            samples.append(row)
            if len(samples)>80:
                raise ValueError('已记录80个精细试夹点；请撤销错误样本或重新规划')
            circles=[sample for sample in config.get('material_center_samples',[])
                     if sample.get('id') not in replaced_ids]
            if circle_row is not None:
                circles=[sample for sample in circles if sample.get('id')!=circle_row['id']]
                circles.append(circle_row)
            config['material_center_samples']=circles
            config['fine_grasp_samples']=samples
            self.save()
            return len(config['fine_grasp_samples'])

    def remove_last_fine_grasp_sample(self):
        with self.lock:
            config=self.data['height_grasp']
            if not config or not config.get('fine_grasp_samples'):
                raise ValueError('没有可删除的精细试夹点')
            removed=config['fine_grasp_samples'].pop()
            if 'id' in removed:
                config['material_center_samples']=[row for row in config.get('material_center_samples',[])
                                                   if row.get('id')!=removed['id']]
            self.save()
            return removed

    def fiducial_sample(self,frame):
        obj,img,tags=board_correspondences(frame,minimum=6)
        with self.lock:
            if len(self.fiducial_samples)>=25: raise ValueError('已采集25张；请计算或清空')
            center=np.mean(img,axis=0)
            span=np.ptp(img,axis=0)
            if any(np.linalg.norm(center-np.mean(old_img,axis=0))<10 and
                   np.linalg.norm(span-np.ptp(old_img,axis=0))<10 for _,old_img in self.fiducial_samples):
                raise ValueError('与已有样本位置太相似，请移动标定板并改变倾角')
            self.fiducial_samples.append((obj.copy(),img.copy()))
        return dict(tags=len(tags),ids=[tag['id'] for tag in tags],samples=len(self.fiducial_samples))

    def fit_fiducial_lens(self):
        with self.lock:
            self.data['lens']=calibrate_fiducial_camera(self.fiducial_samples,(640,480))
            self.data.update(undistort=False,points=[],plane=None,fiducial_ground=None,height_grasp=None,
                             arm_xy_samples=[],arm_xy_fit=None)
            self.save()
            return copy.deepcopy(self.data['lens'])

    def fit_fiducial_ground(self,frame,origin_x_mm,origin_y_mm,tag_mm=30):
        origin_x_mm=number(origin_x_mm);origin_y_mm=number(origin_y_mm)
        with self.lock:
            if not self.data['lens'] or self.data['lens'].get('pattern')!='swust-fiducial-v1':
                raise ValueError('先用标签板采集至少12张并计算镜头参数')
            result=estimate_ground(frame,self.data['lens'],origin_x_mm,origin_y_mm,tag_mm)
            result['fiducial_tag_mm']=float(tag_mm)
            self.data.update(fiducial_ground=result,height_grasp=None,
                             arm_xy_samples=[],arm_xy_fit=None)
            self.save()
            return copy.deepcopy(result)

    def use_plane_for_height_grasp(self):
        with self.lock:
            config=self.data['height_grasp']
            if not config:
                raise ValueError('先完成机械参数保存')
            h,pixels,corners=self._measured_grasp_map()
            updated=dict(config,corners_uv=pixels.tolist(),corners_xy_mm=corners.tolist(),
                         ground_h=h.tolist(),sampled_pixel_hull=self.data['plane']['sampled_pixel_hull'],
                         full_frame_fit=True,
                         mapping_source='measured_plane',
                         pixel_input='undistorted',camera_matrix=self.data['lens']['matrix'],
                         distortion=self.data['lens']['distortion'])
            validated=calibrate_height(updated)
            validated['ground_h']=h.tolist()
            validated['sampled_pixel_hull']=self.data['plane']['sampled_pixel_hull']
            self.data['height_grasp']=validated
            self.save()
            return copy.deepcopy(validated)

    def _measured_grasp_map(self):
        plane=self.data['plane']
        if not plane:
            raise ValueError('先完成地面平面拟合')
        if not self.data['reference_confirmed']:
            raise ValueError('先保存P01相对车身的实测原点')
        if abs(self.data['height_mm'])>0.01:
            raise ValueError('夹取需要地面映射；请把标定板放在地面并将板面离地高度设为0，再重新采样')
        if not plane['undistort'] or not self.data['undistort'] or not self.data['lens']:
            raise ValueError('边缘抓取需先标定镜头、开启网页去畸变并重采平面点')
        h=np.asarray(plane['pixel_to_board_mm'],dtype=float)
        translation=np.array([[1,0,self.data['origin_x_mm']],
                              [0,1,self.data['origin_y_mm']],[0,0,1]],dtype=float)
        h=translation@h
        h=h/h[2,2]
        pixels=np.array([[2,0],[637,0],[637,479],[2,479]],dtype=np.float32)
        corners=cv2.perspectiveTransform(pixels.reshape(-1,1,2),h).reshape(-1,2)
        return h,pixels,corners

    def configure_raw_grasp(self,camera_x_mm,camera_y_mm,camera_height_mm,
                            target_height_mm,grasp_lift_mm):
        with self.lock:
            arm=self.data['arm_xy_fit']
            if not arm or arm.get('mapping_source')!='measured_plane':
                raise ValueError('先用当前地面标定拟合机械臂圆周参数')
            h,pixels,corners=self._measured_grasp_map()
            config=dict(corners_uv=pixels.tolist(),corners_xy_mm=corners.tolist(),
                        ground_h=h.tolist(),sampled_pixel_hull=self.data['plane']['sampled_pixel_hull'],
                        full_frame_fit=True,
                        mapping_source='measured_plane',pixel_input='undistorted',
                        camera_matrix=self.data['lens']['matrix'],
                        distortion=self.data['lens']['distortion'],
                        camera_x_mm=number(camera_x_mm),camera_y_mm=number(camera_y_mm),
                        camera_height_mm=number(camera_height_mm,1),
                        target_height_mm=number(target_height_mm,0),
                        grasp_lift_mm=number(grasp_lift_mm,0,135),
                        push_min_mm=1,push_max_mm=PUSH_MAX_MM,yaw_min_deg=0,yaw_max_deg=360,
                        measured_push_min_mm=arm['measured_push_min_mm'],
                        measured_push_max_mm=arm['measured_push_max_mm'],
                        target_height_uncertainty_mm=5)
            for key in ('pivot_x_mm','pivot_y_mm','reach_offset_mm','reach_per_push',
                        'yaw_center_deg','yaw_sign'):
                config[key]=arm[key]
            validated=calibrate_height(config)
            self.data['height_grasp']=validated
            self.save()
            return copy.deepcopy(validated)

    def arm_xy_sample(self,u,v,push_mm,yaw_deg):
        push_mm=number(push_mm);yaw_deg=number(yaw_deg)
        with self.lock:
            observed=self._plane_body_xy(u,v)
            row=dict(push_mm=push_mm,yaw_deg=yaw_deg,**observed)
            self.data['arm_xy_samples'].append(row)
            self.data['arm_xy_samples']=self.data['arm_xy_samples'][-30:]
            self.data['arm_xy_fit']=None
            self._invalidate_measured_plane_grasp()
            self.save();return copy.deepcopy(row)

    def fit_arm_xy(self):
        with self.lock:
            if not self.data['plane']:
                raise ValueError('先完成当前地面平面拟合')
            samples=[]
            hull=np.asarray(self.data['plane']['sampled_pixel_hull'],np.float32)
            extrapolation=[]
            for row in self.data['arm_xy_samples']:
                extrapolation.append(max(0.0,-cv2.pointPolygonTest(
                    hull,(float(row['u']),float(row['v'])),True)))
                samples.append(dict(row,**self._plane_body_xy(row['u'],row['v'],sample_margin_px=15)))
            result=fit_arm_xy(samples)
            result['mapping_source']='measured_plane'
            result['measured_push_min_mm']=min(row['push_mm'] for row in samples)
            result['measured_push_max_mm']=max(row['push_mm'] for row in samples)
            result['metrics']['max_sample_extrapolation_px']=max(extrapolation)
            old=self.data['arm_xy_fit']
            if old and any(abs(old.get(key,float('inf'))-result[key])>1e-6 for key in
                           ('pivot_x_mm','pivot_y_mm','reach_offset_mm','reach_per_push',
                            'yaw_center_deg','yaw_sign')):
                self._invalidate_measured_plane_grasp()
            self.data['arm_xy_samples']=samples
            self.data['arm_xy_fit']=result
            self.save();return copy.deepcopy(result)

    def _plane_body_xy(self,u,v,sample_margin_px=0):
        if not self.data['plane'] or not self.data['reference_confirmed']:
            raise ValueError('先完成地面平面拟合并保存 P01 车身原点')
        if abs(self.data['height_mm'])>0.01:
            raise ValueError('圆周解算需要地面 0 mm 标定；请核对标定板高度')
        if self.data['plane']['undistort']!=self.data['undistort']:
            raise ValueError('去畸变模式与平面标定不一致，请重新拟合')
        u=number(u,0,639);v=number(v,0,479)
        hull=np.asarray(self.data['plane']['sampled_pixel_hull'],np.float32)
        if not self.data['plane'].get('full_frame_fit') and cv2.pointPolygonTest(hull,(u,v),True)<-sample_margin_px:
            raise ValueError('目标在标定点覆盖范围外，请补采该区域')
        board=project(np.asarray(self.data['plane']['pixel_to_board_mm']),np.array([[u,v]]))[0]
        return dict(x_mm=float(board[0]+self.data['origin_x_mm']),
                    y_mm=float(board[1]+self.data['origin_y_mm']),u=u,v=v)

    def circular_solve(self,u,v,target_height_mm=0,camera_x_mm=None,camera_y_mm=None,
                       camera_height_mm=None,lift_zero_height_mm=None,lift_per_mm=None,
                       preview_full_frame=False,grasp_lift_mm=None):
        with self.lock:
            geometry=self.data['arm_xy_fit']
            if not geometry or geometry.get('mapping_source')!='measured_plane':
                geometry=self.data['height_grasp']
                if not geometry or geometry.get('mapping_source')!='measured_plane':
                    raise ValueError('先保存与当前地面映射对应的机械臂圆周参数')
            observed=self._plane_body_xy(u,v,sample_margin_px=math.inf if preview_full_frame else 0)
            hull=np.asarray(self.data['plane']['sampled_pixel_hull'],np.float32)
            signed_distance=cv2.pointPolygonTest(hull,(observed['u'],observed['v']),True)
            z=number(target_height_mm,0)
            x=observed['x_mm'];y=observed['y_mm']
            if z:
                cx=number(camera_x_mm);cy=number(camera_y_mm);h=number(camera_height_mm)
                if h<=z: raise ValueError('相机光心高度必须高于目标顶面')
                scale=(h-z)/h
                x=cx+(x-cx)*scale;y=cy+(y-cy)*scale
            polar=polar_inverse(x,y,geometry)
            result=dict(x_mm=float(x),y_mm=float(y),ground_x_mm=observed['x_mm'],
                        ground_y_mm=observed['y_mm'],target_height_mm=z,**polar,
                        within_measured_push_range=geometry.get('measured_push_min_mm',geometry.get('push_min_mm',float('-inf')))<=polar['push_mm']<=geometry.get('measured_push_max_mm',geometry.get('push_max_mm',float('inf'))),
                        measured_push_range_known='measured_push_min_mm' in geometry and 'measured_push_max_mm' in geometry,
                        inside_sampled_hull=signed_distance>=0,
                        extrapolation_distance_px=max(0.0,-signed_distance),
                        preview_only=bool(preview_full_frame))
            if grasp_lift_mm is not None:
                result['lift_mm']=number(grasp_lift_mm,0,135)
            elif lift_zero_height_mm is not None and lift_per_mm is not None:
                result['lift_mm']=(number(lift_zero_height_mm)-z)*number(lift_per_mm,0)
            return result

    def lift_sample(self,lift_mm,contact_height_mm):
        row=dict(lift_mm=number(lift_mm),contact_height_mm=number(contact_height_mm))
        with self.lock:
            self.data['lift_samples'].append(row)
            self.data['lift_samples']=self.data['lift_samples'][-12:]
            self.data['lift_fit']=None;self.save();return copy.deepcopy(row)

    def fit_lift(self):
        with self.lock:
            result=fit_lift(self.data['lift_samples'])
            self.data['lift_fit']=result;self.save();return copy.deepcopy(result)

    def lens_sample(self,frame):
        gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        ok,corners=cv2.findChessboardCorners(gray,(9,6),cv2.CALIB_CB_ADAPTIVE_THRESH|cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok: raise ValueError('未找到9×6内角点，请让棋盘完整清晰地出现在画面中')
        corners=cv2.cornerSubPix(gray,corners,(11,11),(-1,-1),
                                (cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,30,.001))
        with self.lock:
            if len(self.samples)>=25: raise ValueError('已采集25张；请计算或清空')
            if any(float(np.sqrt(np.mean((s-corners)**2)))<8 for s in self.samples):
                raise ValueError('与已有样本太相似，请移动棋盘位置或改变倾角')
            self.samples.append(corners)

    def fit_lens(self):
        with self.lock:
            if len(self.samples)<15: raise ValueError('至少15个不同姿态样本，覆盖中心与四角')
            obj=np.zeros((54,3),np.float32);obj[:,:2]=np.mgrid[0:9,0:6].T.reshape(-1,2)*20
            rms,k,d,_,_=cv2.calibrateCamera([obj.copy() for _ in self.samples],self.samples,(640,480),None,None)
            if not math.isfinite(rms) or rms>1 or not np.isfinite(k).all() or not np.isfinite(d).all():
                raise ValueError('重投影RMS %.2fpx，要求不超过1px；重新采样'%rms)
            self.data['lens']=dict(rms_px=float(rms),matrix=k.tolist(),distortion=d.tolist(),
                                   image_size=[640,480],square_mm=20,inner_corners=[9,6],sample_count=len(self.samples))
            self.data.update(points=[],plane=None,arm_xy_fit=None)
            self.save()

    def correct(self,frame):
        with self.lock: lens=copy.deepcopy(self.data['lens']) if self.data['undistort'] else None
        if lens:
            return cv2.undistort(frame,np.array(lens['matrix']),np.array(lens['distortion']))
        return frame.copy()

    def predict(self,u,v):
        uv=np.array([[number(u,0,639),number(v,0,479)]])
        with self.lock: data=copy.deepcopy(self.data)
        if not data['plane']: raise ValueError('先完成平面标定')
        if not data['reference_confirmed']: raise ValueError('先实测并保存P01原点与高度，默认0不能当作机械原点')
        hull=np.array(data['plane']['sampled_pixel_hull'],np.float32)
        if not data['plane'].get('full_frame_fit') and cv2.pointPolygonTest(hull,tuple(uv[0]),False)<0:
            raise ValueError('目标在采样覆盖范围之外，不能外推')
        extrapolation=max(0.0,-cv2.pointPolygonTest(hull,tuple(uv[0]),True))
        xy=project(np.array(data['plane']['pixel_to_board_mm']),uv)[0]
        result=dict(board_x_mm=float(xy[0]),board_y_mm=float(xy[1]),
                    lateral_mm=float(xy[0]+data['origin_x_mm']),
                    wheel_distance_mm=float(xy[1]+data['origin_y_mm']),push_mm=None,
                    height_mm=data['height_mm'],within_mechanical_samples=False,
                    extrapolation_distance_px=float(extrapolation))
        if data['mechanical']:
            m=data['mechanical'];push=(result['wheel_distance_mm']-m['offset_mm'])/m['scale']
            result.update(push_mm=float(push),within_mechanical_samples=m['measured_push_min']<=push<=m['measured_push_max'])
        return result
