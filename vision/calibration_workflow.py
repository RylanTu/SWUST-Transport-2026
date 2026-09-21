"""Persistent, hardware-free calibration workflow used by the web panel."""
import copy
import json
import math
from pathlib import Path
import threading
import cv2
import numpy as np
from plane_calibration import fit, project
from height_grasp import calibrate as calibrate_height, solve as solve_height
from fiducial_calibration import (board_correspondences, calibrate_camera as calibrate_fiducial_camera,
                                  estimate_ground, ground_point_from_pixel, fit_arm_xy, fit_lift)


def number(value,low,high):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not low<=value<=high:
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

    def edit(self,op,data):
        with self.lock:
            if op=='height_grasp':
                self.data['height_grasp']=calibrate_height(data['config'])
            elif op=='point':
                index=data.get('index')
                if isinstance(index,bool) or not isinstance(index,int) or not 1<=index<=15:
                    raise ValueError('点号必须是1至15')
                row=dict(id='P%02d'%index,u=number(data.get('u'),0,639),v=number(data.get('v'),0,479),
                         x_mm=((index-1)%5)*40,y_mm=((index-1)//5)*40,
                         role='train' if index<=10 else 'check')
                self.data['points']=[p for p in self.data['points'] if p['id']!=row['id']]+[row]
                self.data['points'].sort(key=lambda p:p['id'])
                self.data['plane']=None
            elif op=='clear_points':
                self.data.update(points=[],plane=None)
            elif op=='fit_plane':
                result=fit(self.data['points'])
                if result['metrics']['check']['max_mm']>3:
                    raise ValueError('独立验证最大误差%.2fmm超过3mm；检查采样和畸变'%result['metrics']['check']['max_mm'])
                result['undistort']=self.data['undistort']
                self.data['plane']=result
            elif op=='reference':
                values={k:number(data.get(k),-1000,1000) for k in ('origin_x_mm','origin_y_mm')}
                values['height_mm']=number(data.get('height_mm'),0,500)
                values['reference_confirmed']=True
                self.data.update(values)
            elif op=='mechanical_point':
                if data.get('role') not in ('train','check'): raise ValueError('选择拟合或验证点')
                if len(self.data['mechanical_points'])>=20: raise ValueError('最多20个机械采样点，请先清空')
                row=dict(push_mm=number(data.get('push_mm'),-122,200),
                         distance_mm=number(data.get('distance_mm'),-500,1000),role=data['role'])
                self.data['mechanical_points'].append(row)
                self.data['mechanical']=None
            elif op=='clear_mechanical': self.data.update(mechanical_points=[],mechanical=None)
            elif op=='fit_mechanical':
                train=[p for p in self.data['mechanical_points'] if p['role']=='train']
                check=[p for p in self.data['mechanical_points'] if p['role']=='check']
                if len(train)<2 or not check: raise ValueError('至少2个不同前推量的拟合点和1个独立验证点')
                x=np.array([p['push_mm'] for p in train]);y=np.array([p['distance_mm'] for p in train])
                if x.max()-x.min()<5: raise ValueError('拟合前推跨度至少5mm')
                a,b=np.linalg.lstsq(np.column_stack((x,np.ones(len(x)))),y,rcond=None)[0]
                if not .1<=a<=10: raise ValueError('前推比例应为正数0.1至10，请检查坐标方向')
                error=max(abs(a*p['push_mm']+b-p['distance_mm']) for p in check)
                if error>3: raise ValueError('机械独立验证误差%.2fmm超过3mm'%error)
                self.data['mechanical']=dict(scale=float(a),offset_mm=float(b),max_check_error_mm=float(error),
                                             measured_push_min=float(x.min()),measured_push_max=float(x.max()))
            elif op=='undistort':
                if not isinstance(data.get('enabled'),bool): raise ValueError('校正开关无效')
                if data['enabled'] and not self.data['lens']: raise ValueError('先完成镜头标定')
                if data['enabled']!=self.data['undistort']:
                    self.data.update(undistort=data['enabled'],points=[],plane=None)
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

    def fit_fiducial_ground(self,frame,origin_x_mm,origin_y_mm):
        origin_x_mm=number(origin_x_mm,-2000,2000);origin_y_mm=number(origin_y_mm,-2000,2000)
        with self.lock:
            if not self.data['lens'] or self.data['lens'].get('pattern')!='swust-fiducial-v1':
                raise ValueError('先用标签板采集至少12张并计算镜头参数')
            result=estimate_ground(frame,self.data['lens'],origin_x_mm,origin_y_mm)
            self.data.update(fiducial_ground=result,height_grasp=None,
                             arm_xy_samples=[],arm_xy_fit=None)
            self.save()
            return copy.deepcopy(result)

    def arm_xy_sample(self,u,v,push_mm,yaw_deg):
        push_mm=number(push_mm,-122,65);yaw_deg=number(yaw_deg,0,270)
        with self.lock:
            if not self.data['lens'] or not self.data['fiducial_ground']:
                raise ValueError('先完成标签镜头标定和地面标定')
            observed=ground_point_from_pixel(number(u,0,639),number(v,0,479),
                                             self.data['lens'],self.data['fiducial_ground'])
            row=dict(push_mm=push_mm,yaw_deg=yaw_deg,**observed)
            self.data['arm_xy_samples'].append(row)
            self.data['arm_xy_samples']=self.data['arm_xy_samples'][-30:]
            self.data['arm_xy_fit']=None
            self.save();return copy.deepcopy(row)

    def fit_arm_xy(self):
        with self.lock:
            result=fit_arm_xy(self.data['arm_xy_samples'])
            self.data['arm_xy_fit']=result;self.save();return copy.deepcopy(result)

    def lift_sample(self,lift_mm,contact_height_mm):
        row=dict(lift_mm=number(lift_mm,0,135),contact_height_mm=number(contact_height_mm,0,500))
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
            self.data.update(points=[],plane=None)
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
        if cv2.pointPolygonTest(hull,tuple(uv[0]),False)<0: raise ValueError('目标在采样覆盖范围之外，不能外推')
        xy=project(np.array(data['plane']['pixel_to_board_mm']),uv)[0]
        result=dict(board_x_mm=float(xy[0]),board_y_mm=float(xy[1]),
                    lateral_mm=float(xy[0]+data['origin_x_mm']),
                    wheel_distance_mm=float(xy[1]+data['origin_y_mm']),push_mm=None,
                    height_mm=data['height_mm'],within_mechanical_samples=False)
        if data['mechanical']:
            m=data['mechanical'];push=(result['wheel_distance_mm']-m['offset_mm'])/m['scale']
            result.update(push_mm=float(push),within_mechanical_samples=m['measured_push_min']<=push<=m['measured_push_max'])
        return result
