"""Jetson LAN calibration panel. Python3.6+, existing OpenCV/pyserial only."""
import argparse
from color_threshold_samples import ColorThresholdSamples
import copy
import json
import math
import os
from pathlib import Path
import secrets
import signal
import re
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import serial
from recognition import (open_camera, working_frame, material_top_circles,
                         color_mask, COLOR_CALIBRATION, RecognitionError)
from station_ring import find_station_center
from mechanical_calibration_client import request
from calibration_workflow import Workflow
from navigation_calibration import Navigation
from height_grasp import (header as height_header, solve as height_solve,
                          compensated_pose, arm_xy_at_pose, fine_grid_plan, PUSH_MAX_MM)
from material_center_calibration import (match_center, select_top_candidate,
                                         candidate_region_is_full)
from material_circle_fast import material_color_mask
from placement_calibration import PlacementCalibration, header as placement_header
from placement_alignment import respond_station

SPECS = {
    'center_u': (340,0,639,False,'RAW_IMAGE_CENTER_U'),
    'center_v': (140,0,479,False,'RAW_IMAGE_CENTER_V'),
    'xx': (1.5326,-5,5,False,'RAW_ALIGN_XX_MM_PER_PX'),
    'xy': (0,-5,5,False,'RAW_ALIGN_XY_MM_PER_PX'),
    'yx': (0,-5,5,False,'RAW_ALIGN_YX_MM_PER_PX'),
    'yy': (1.5326,-5,5,False,'RAW_ALIGN_YY_MM_PER_PX'),
    'tolerance_px': (2,.5,20,False,'RAW_ALIGN_TOLERANCE_PX'),
    'confirmations': (2,1,5,True,'RAW_ALIGN_CONFIRMATIONS'),
    'max_rounds': (20,2,30,True,'RAW_ALIGN_MAX_ROUNDS'),
    'max_step_mm': (10,0,60,False,'RAW_ALIGN_MAX_STEP_MM'),
    'max_total_mm': (0,0,200,False,'RAW_ALIGN_MAX_TOTAL_MM'),
    'align_speed': (25,5,40,True,'RAW_ALIGN_SPEED'),
    'settle_ms': (500,100,3000,True,'RAW_ALIGN_SETTLE_MS'),
    'vision_timeout_ms': (5000,1000,30000,True,'RAW_ALIGN_VISION_TIMEOUT_MS'),
    'pause_timeout_ms': (3000,1000,10000,True,'RAW_ALIGN_PAUSE_TIMEOUT_MS'),
    'ready_push_mm': (40,0,PUSH_MAX_MM,True,'RAW_DEBUG_READY_PUSH_MM'),
    'grab_height_mm': (45,1,135,True,'RAW_DEBUG_GRAB_HEIGHT_MM'),
    'lift_max_mm': (135,1,135,True,'RAW_DEBUG_LIFT_MAX_MM'),
    'push_limit_mm': (PUSH_MAX_MM,0,PUSH_MAX_MM,True,'RAW_DEBUG_PUSH_LIMIT_MM'),
    'yaw_actual_deg': (180,0,360,False,None),
    'push_pulses_per_mm': (25.465,1,200,False,'RAW_DEBUG_PUSH_PULSES_PER_MM'),
}
VERSIONS = ('CAL READY','CAL PUSH V2','CAL PUSH V3','CAL PUSH V4','RAW GRAB V1','RAW GRAB V2','RAW GRAB V3','RAW GRAB V4','RAW GRAB V5','RAW GRAB V6','RAW GRAB V7','NAV POINT V1','NAV POINT V2')


def material_candidates(frame, config=None):
    """Show the same complete top caps that formal raw-area grasp can select."""
    rows=[row for row in material_top_circles(frame,None,hough_param2=15)
          if row['color']!='2' or abs(row['r']-36)<=36*.2]
    # Black uses the same measured cap size as formal grasping. An unrestricted
    # radius can display the larger body/shadow while the real cap is missing.
    rows.extend(row for row in material_top_circles(frame,36,allow_black=True,
                                                    hough_param2=15)
                if row['color']=='5')
    present={row['color'] for row in rows}
    if frame is not None and len(present)<6:
        rows.extend(row for row in material_top_circles(frame,36,allow_black=True,
                                                       hough_param2=15)
                    if row.get('partial') and row['color'] not in present)
    if frame is None or not config:
        return rows
    rows=[row for row in rows if candidate_region_is_full(frame,row,row['color'],color_mask)]
    selected=[]
    for row in sorted(rows,key=lambda item:item['quality'],reverse=True):
        if any(row['color']==other['color'] and
               math.hypot(row['u']-other['u'],row['v']-other['v'])<
               max(row['r'],other['r'])*1.3 for other in selected):
            continue
        cluster=[other for other in rows if other['color']==row['color'] and
                 math.hypot(row['u']-other['u'],row['v']-other['v'])<row['r']*1.3]
        selected.append(select_top_candidate(cluster,config))
    return selected


def tenth(value,label):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
        raise ValueError(label+'必须是有限数值')
    scaled=round(value*10)
    if abs(value*10-scaled)>1e-6:
        raise ValueError(label+'最多支持1位小数（0.1单位）')
    return int(scaled)


def push_commands(current,target,precise):
    if precise:
        now=tenth(current,'当前推出量');end=tenth(target,'目标推出量');result=[]
        while now!=end:
            step=max(-50,min(50,end-now));result.append(('f',step));now+=step
        return result
    if target!=int(target): raise ValueError('小数推出动作需要 RAW GRAB V7 固件')
    now=int(current);end=int(target);result=[]
    while now!=end:
        step=max(-5,min(5,end-now));result.append(('F',step));now+=step
    return result


def yaw_commands(current,target,precise):
    if precise:
        now=tenth(current,'当前角度');end=tenth(target,'目标角度');result=[]
        if abs(end-now)<=50:
            if end!=now: result.append(('r',end-now))
            return result
        whole=int(round(target))
        # R is checked against the PWM-derived angle, which can differ slightly
        # from the requested integer. Leave one degree of margin per step.
        while abs(whole*10-now)>40:
            next_angle=(min(whole,math.floor(now/10+4)) if whole*10>now else
                        max(whole,math.ceil(now/10-4)))
            result.append(('R',next_angle));now=next_angle*10
        if now!=whole*10:
            result.append(('R',whole));now=whole*10
        if now!=end: result.append(('r',end-now))
        return result
    if target!=int(target): raise ValueError('小数旋转动作需要 RAW GRAB V7 固件')
    now=int(current);end=int(target);result=[]
    while now!=end:
        now+=max(-5,min(5,end-now));result.append(('R',now))
    return result


def fine_verify_commands(pose):
    """升降软件量向上减小；每个主控 D 指令最多走 10 mm。"""
    if pose['claw']!='闭爪':
        raise ValueError('请先闭爪并确认夹住当前物块')
    if pose['lift_mm'] is None or pose['lift_mm']<20:
        raise ValueError('当前下降量不足20mm，不能执行上移20mm验证')
    lift=pose['lift_mm']
    return [('D',lift-10),('D',lift-20)],lift-20


def check_fine_record(trial,pose,confirmed):
    """悬空验证、人工确认、主控姿态三者都满足才允许保存样本。"""
    if confirmed is not True:
        raise ValueError('请上移20mm后现场确认物块仍被夹住')
    if not trial.get('verify_lift_done'):
        raise ValueError('请先点击“一键上移20mm”，完成悬空夹取验证')
    if pose is None: return
    if not pose['pose_ready'] or pose['pose_source']!='主控回报':
        raise ValueError('主控姿态未建立')
    if pose['claw']!='闭爪':
        raise ValueError('夹爪已松开，不能记录夹取样本')
    if (pose['lift_mm']!=trial['verify_lift_mm'] or
            pose['push_mm']!=trial['verify_push_mm'] or
            pose['yaw_deg']!=trial['verify_yaw_deg']):
        raise ValueError('主控姿态在上提验证后发生变化，请重新上提验证')


def validate_settings(changes, current=None):
    result=dict((key,spec[0]) for key,spec in SPECS.items())
    if current: result.update(current)
    if not isinstance(changes,dict) or set(changes)-set(SPECS):
        raise ValueError('参数名称无效')
    result.update(changes)
    for key,value in result.items():
        _,low,high,integer,_=SPECS[key]
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
            raise ValueError(key+' 必须是有限数值')
        if not low<=value<=high or (integer and value!=int(value)):
            raise ValueError(key+' 超出允许范围')
        result[key]=int(value) if integer else float(value)
    if result['confirmations']>result['max_rounds']:
        raise ValueError('确认次数不能超过识别轮数')
    if result['max_total_mm']>0 and result['max_step_mm']>result['max_total_mm']:
        raise ValueError('累计距离不能小于单步上限')
    if result['grab_height_mm']>result['lift_max_mm']:
        raise ValueError('抓取高度不能超过升降上限')
    return result


def render_header(settings):
    s=validate_settings(settings)
    rows=['#ifndef RAW_GRAB_CONFIG_H','#define RAW_GRAB_CONFIG_H','',
          '/* Exported by Jetson calibration panel. Rebuild and flash to apply. */']
    for key,spec in SPECS.items():
        if spec[4]:
            value=str(s[key]) if spec[3] else ('%.6f'%s[key]).rstrip('0').rstrip('.')
            if not spec[3]:
                if '.' not in value: value+='.0'
                value+='f'
            rows.append('#define %s %s'%(spec[4],value))
    rows.append('#define RAW_DEBUG_YAW_COMMAND_DEG %.6ff'%(s['yaw_actual_deg']))
    rows.extend(['','#endif',''])
    return '\n'.join(rows)


def uart_users(path):
    result=subprocess.run(['fuser',path],stdout=subprocess.PIPE,stderr=subprocess.DEVNULL)
    return [int(pid) for pid in result.stdout.split() if pid.isdigit() and int(pid)!=os.getpid()]


class Panel:
    def __init__(self,settings_path,port='/dev/ttyUSB0'):
        self.settings_path=Path(settings_path)
        self.port=port
        self.lock=threading.RLock()
        self.threshold_samples=ColorThresholdSamples()
        self.motion_lock=threading.Lock()
        self.cancel=threading.Event()
        self.token=secrets.token_urlsafe(24)
        self.settings=validate_settings({})
        if self.settings_path.exists():
            saved=json.loads(self.settings_path.read_text())
            for key in ('ready_push_mm', 'push_limit_mm'):
                if isinstance(saved.get(key), (int, float)):
                    saved[key]=min(saved[key], PUSH_MAX_MM)
            self.settings=validate_settings(saved)
        self.state=dict(version=None,busy=False,job=None,error=None,uncertain=False,
                        push_mm=None,lift_mm=None,yaw_deg=None,claw='未知',events=[],camera='关闭',candidates=[],
                        vision_mode='material',recognition_error=None)
        self.camera_stop=threading.Event()
        self.camera_thread=None
        self.jpeg=None
        self.jpeg_at=0
        self.raw_frame=None
        self.native_frame=None
        self.native_sequence=0
        self.native_at=0
        self.frozen=None
        self.frozen_id=None
        self.frozen_candidates=[]
        self.frozen_detection_error=None
        self.capture_dir=self.settings_path.with_name('calibration_failure_captures')
        self.fine_trial=None
        self.workflow=Workflow(self.settings_path.with_name('calibration_workflow.json'))
        self.placement=PlacementCalibration(self.settings_path.with_name('placement_calibration.json'))
        self.navigation=Navigation(self.settings_path.with_name('navigation_calibration.json'))
        self.state.update(nav_node=None,nav_trim=None,nav_target=None,nav_stop_mode=None,
                          raw_alignment=None,claw_pwm=None,arm_yaw_pwm=None,
                          pose_ready=False,pose_source='网页估算')

    def event(self,text):
        with self.lock:
            self.state['events'].append(dict(time=time.strftime('%H:%M:%S'),text=text))
            self.state['events']=self.state['events'][-40:]

    def snapshot(self):
        with self.lock:
            data=copy.deepcopy(self.state)
            data['settings']=dict(self.settings)
            data['frame_age_seconds']=None if not self.jpeg_at else round(time.monotonic()-self.jpeg_at,1)
            data['calibration']=self.workflow.snapshot()
            data['fine_trial']=copy.deepcopy(self.fine_trial)
            data['navigation']=self.navigation.snapshot()
            data['placement']=self.placement.snapshot()
            return data

    def save_placement_pose(self, data):
        if not self.motion_lock.acquire(False):
            raise ValueError('动作进行中，请等机械臂停稳再保存')
        try:
            with self.lock:
                if self.state['uncertain'] or not self.state['pose_ready'] or self.state['pose_source']!='主控回报':
                    raise ValueError('先查询主控，确认推出、升降和旋转的实际姿态')
                pose = dict(push_mm=self.state['push_mm'], lift_mm=self.state['lift_mm'],
                            yaw_actual_deg=self.state['yaw_deg'],
                            confirmed=data.get('confirmed') is True)
                if data.get('group') == 'tray':
                    pose['pickup_lift_mm']=self.state['lift_mm']
                    pose['dropoff_lift_mm']=data.get('dropoff_lift_mm')
            snapshot=self.placement.save_pose(data.get('group'),data.get('slot'),pose)
            self.event('放置位实测值已保存：%s %s；下载 placement_config.h 后复制到固件并编译' %
                       (data.get('group'),data.get('slot','')))
            return snapshot
        finally:
            self.motion_lock.release()

    def save_settings(self,changes):
        with self.lock:
            updated=validate_settings(changes,self.settings)
            self.settings_path.parent.mkdir(parents=True,exist_ok=True)
            temporary=self.settings_path.with_suffix('.tmp')
            temporary.write_text(json.dumps(updated,ensure_ascii=False,indent=2)+'\n')
            temporary.replace(self.settings_path)
            self.settings=updated
        self.event('参数已保存；网页预览即时更新，STM32需导出配置后重新烧录')

    def color_threshold(self, data):
        """Read, propose or persist HSV bands; automatic sampling never saves."""
        code=str(data.get('color',''))
        group=data.get('group','material')
        if group not in ('material','ring'): raise ValueError('颜色用途无效')
        if code not in '123456' or len(code)!=1:
            raise ValueError('请选择有效颜色')
        if data.get('operation')=='get':
            return dict(color=code,group=group,bands=copy.deepcopy(
                COLOR_CALIBRATION.ranges(group).get(code, [])),
                sample_count=self.threshold_samples.count(group,code))
        operation=data.get('operation')
        if operation=='clear_samples':
            with self.lock: self.threshold_samples.clear(group,code)
            return dict(color=code,group=group,sample_count=0)
        if operation=='auto' and data.get('use_samples') is True:
            with self.lock: result=self.threshold_samples.propose(group,code)
            result.update(color=code,group=group)
            return result
        if operation in ('auto','sample'):
            with self.lock:
                if not self.frozen or not self.frozen_id or data.get('frame_id')!=self.frozen_id:
                    raise ValueError('画面已变化，请重新冻结并框选颜色区域')
                frozen=self.frozen
            frame=cv2.imdecode(np.frombuffer(frozen,dtype=np.uint8),cv2.IMREAD_COLOR)
            if frame is None: raise ValueError('冻结图像无法读取')
            roi=data.get('roi',{})
            if not isinstance(roi,dict) or any(type(roi.get(k)) is not int for k in ('x','y','width','height')):
                raise ValueError('请在冻结画面上框选颜色区域')
            x,y,w,h=(roi[k] for k in ('x','y','width','height'))
            if w<10 or h<10 or x<0 or y<0 or x+w>frame.shape[1] or y+h>frame.shape[0]:
                raise ValueError('采样框至少 10×10 像素，且必须位于画面内')
            points=cv2.cvtColor(frame[y:y+h,x:x+w],cv2.COLOR_BGR2HSV).reshape(-1,3)
            try:
                with self.lock:
                    if operation=='sample':
                        count=self.threshold_samples.add(COLOR_CALIBRATION,group,code,points)
                        return dict(color=code,group=group,sample_count=count,saved=False)
                    result=ColorThresholdSamples.estimate(COLOR_CALIBRATION,group,code,points)
            except RecognitionError:
                raise ValueError('采样颜色不集中或位置间色相差异太大，请避开背景和强反光')
            result.update(color=code,group=group,roi=roi,saved=False,sample_count=1)
            return result
        if data.get('operation')!='save':
            raise ValueError('颜色阈值操作无效')
        bands=data.get('bands')
        if not isinstance(bands,list) or len(bands) not in (1,2):
            raise ValueError('HSV 色带格式无效')
        updated=copy.deepcopy(COLOR_CALIBRATION.saved)
        updated['groups'][group]['ranges'][code]=bands
        COLOR_CALIBRATION.validate(updated)
        path=COLOR_CALIBRATION.path
        path.parent.mkdir(parents=True,exist_ok=True)
        temporary=path.with_name(path.name+'.tmp')
        temporary.write_text(json.dumps(updated,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        temporary.replace(path)
        COLOR_CALIBRATION.saved=updated
        self.event('已保存%s%s色HSV阈值'%('物块' if group=='material' else '圆环',{'1':'红','2':'黄','3':'蓝','4':'绿','5':'黑','6':'青'}[code]))
        return dict(ok=True,color=code,group=group,bands=copy.deepcopy(bands))

    def threshold_preview(self, code, bands=None, group='material'):
        """Render a saved or proposed production mask on the corrected frozen frame."""
        if str(code) not in '123456' or len(str(code))!=1:
            raise ValueError('颜色无效')
        if group not in ('material','ring'): raise ValueError('颜色用途无效')
        if bands is not None:
            candidate=copy.deepcopy(COLOR_CALIBRATION.saved)
            candidate['groups'][group]['ranges'][str(code)]=bands
            COLOR_CALIBRATION.validate(candidate)
        with self.lock:
            frozen=self.frozen
        if not frozen:
            raise ValueError('请先启动相机并冻结一帧画面')
        frame=cv2.imdecode(np.frombuffer(frozen,dtype=np.uint8),cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError('冻结图像无法读取')
        hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
        if bands is None: mask=color_mask(hsv,str(code),group)
        elif group=='material': mask=material_color_mask(hsv,str(code),bands)
        else:
            mask=np.zeros(hsv.shape[:2],np.uint8)
            for low,high in bands:
                mask|=cv2.inRange(hsv,np.array(low,dtype=np.uint8),np.array(high,dtype=np.uint8))
        overlay=frame.copy()
        overlay[mask>0]=(40,220,90)
        preview=cv2.addWeighted(frame,.58,overlay,.42,0)
        cv2.putText(preview,'HSV mask: '+str(code)+'  pixels: '+str(int(cv2.countNonZero(mask))),
                    (10,24),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),2)
        ok,jpg=cv2.imencode('.jpg',preview,[cv2.IMWRITE_JPEG_QUALITY,88])
        if not ok: raise ValueError('阈值预览生成失败')
        return jpg.tobytes()

    def save_failed_frame(self, data):
        frame_id=data.get('frame_id')
        with self.lock:
            if not frame_id or frame_id!=self.frozen_id or not self.frozen:
                raise ValueError('冻结画面已失效，请重新冻结后保存')
            jpg=bytes(self.frozen)
            candidates=copy.deepcopy(self.frozen_candidates)
            detection_error=self.frozen_detection_error
        now=time.strftime('%Y%m%d-%H%M%S')
        suffix=secrets.token_hex(3)
        stem=now+'-'+suffix
        self.capture_dir.mkdir(parents=True,exist_ok=True)
        label=str(data.get('label','识别失败'))[:120]
        color=str(data.get('color',''))
        if color and (len(color)!=1 or color not in '123456'): raise ValueError('颜色无效')
        selected=data.get('selected')
        if selected is not None:
            if not isinstance(selected,dict): raise ValueError('手动选点格式无效')
            u,v=selected.get('u'),selected.get('v')
            if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in (u,v)) or not (0<=u<640 and 0<=v<480):
                raise ValueError('手动选点超出画面')
            selected=dict(u=float(u),v=float(v))
        metadata=dict(time=time.strftime('%Y-%m-%d %H:%M:%S'),frame_id=frame_id,
                      label=label,color=color or None,selected=selected,
                      image_space='corrected_640x480',
                      material_threshold_bands=copy.deepcopy(COLOR_CALIBRATION.ranges('material').get(color)) if color else None,
                      candidate_count=len(candidates),candidates=candidates,
                      detection_error=detection_error,
                      recognized_selected_color=any(c['color']==color for c in candidates) if color else None)
        (self.capture_dir/(stem+'.jpg')).write_bytes(jpg)
        (self.capture_dir/(stem+'.json')).write_text(json.dumps(metadata,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        self.event('精细标定画面已保存：'+stem+'.jpg')
        return dict(ok=True,filename=stem+'.jpg',metadata=stem+'.json',
                    url='/captures/'+stem+'.jpg',directory=str(self.capture_dir))

    def start_camera(self):
        if uart_users(self.port):
            raise ValueError('正式视觉或其他程序正在使用串口，请等自动对齐并暂停后再开预览')
        with self.lock:
            if self.camera_thread and self.camera_thread.is_alive(): return
            self.camera_stop.clear()
            self.state.update(camera='启动中',error=None)
            self.camera_thread=threading.Thread(target=self.camera_worker,daemon=True)
            self.camera_thread.start()

    def set_vision_mode(self, mode):
        if mode not in ('material', 'ring'):
            raise ValueError('视觉模式无效')
        with self.lock:
            if self.state['vision_mode'] != mode:
                self.state['vision_mode'] = mode
                self.state['candidates'] = []
                self.state['recognition_error'] = None
                self.fine_trial = None
        self.event('视觉预览模式：' + ('原料物块' if mode == 'material' else '加工区圆环'))

    def stop_camera(self):
        self.camera_stop.set()
        if self.camera_thread: self.camera_thread.join(timeout=3)
        with self.lock:
            self.frozen=None
            self.frozen_id=None
            self.frozen_candidates=[]
            self.frozen_detection_error=None
            self.fine_trial=None

    def camera_worker(self):
        cap=None
        try:
            cap=open_camera('csi:0',group='material')
            if not cap.isOpened(): raise RuntimeError('相机打开失败')
            with self.lock: self.state['camera']='实时预览'
            while not self.camera_stop.is_set():
                ok,native=cap.read()
                if not ok: raise RuntimeError('相机读取失败')
                with self.lock:
                    self.native_frame=native.copy()
                    self.native_sequence+=1
                    self.native_at=time.monotonic()
                raw=working_frame(native)
                with self.lock: self.raw_frame=raw.copy()
                with self.lock:
                    s=dict(self.settings)
                    mode=self.state['vision_mode']
                rows=[]
                if mode == 'ring':
                    frame=self.workflow.correct(raw)
                    target_u,target_v=s['center_u'],s['center_v']
                    result=find_station_center(frame,target=(target_u,target_v))
                    if result is not None:
                        for u,v,r in result['circles']:
                            cv2.circle(frame,(round(u),round(v)),round(r),(255,160,40),1)
                        u,v,r=result['u'],result['v'],result['r']
                        rows.append(dict(u=round(u,1),v=round(v,1),r=round(r,1),kind='ring',
                                         du=round(u-target_u,1),dv=round(v-target_v,1)))
                        cv2.circle(frame,(round(u),round(v)),round(r),(0,230,130),2)
                else:
                    frame=self.workflow.correct(raw)
                    target_u,target_v=s['center_u'],s['center_v']
                    # Show the same colour-specific candidates as the frozen
                    # frame; the old fixed 36 px preview radius hid larger tops.
                    try:
                        material_rows=material_candidates(frame,self.workflow.snapshot().get('height_grasp'))
                        recognition_error=None
                    except Exception as exc:
                        material_rows=[]
                        recognition_error=str(exc)[:200]
                    with self.lock: self.state['recognition_error']=recognition_error
                    for candidate in material_rows:
                        u,v,r=candidate['u'],candidate['v'],candidate['r']
                        rows.append(dict(u=round(u,1),v=round(v,1),r=round(r,1),color=candidate['color'],kind='material',
                                         du=round(u-target_u,1),dv=round(v-target_v,1)))
                        cv2.circle(frame,(round(u),round(v)),round(r),(0,230,130),2)
                cv2.line(frame,(round(target_u),0),(round(target_u),479),(0,220,255),1)
                cv2.line(frame,(0,round(target_v)),(639,round(target_v)),(0,220,255),1)
                cv2.rectangle(frame,(0,0),(639,479),(255,130,0),1)
                cv2.putText(frame,'%s target U %.1f V %.1f'%(mode,target_u,target_v),(12,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,220,255),1)
                if rows:
                    c=rows[0]
                    cv2.putText(frame,'circle %.1f %.1f  error %.1f %.1f'%(c['u'],c['v'],c['du'],c['dv']),(12,465),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,230,130),1)
                ok,jpg=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,80])
                if ok:
                    with self.lock:
                        self.jpeg=jpg.tobytes();self.jpeg_at=time.monotonic();self.state['candidates']=rows
                self.camera_stop.wait(.1)
        except Exception as exc:
            with self.lock: self.state['camera']='错误：'+str(exc)
            self.event('预览失败：'+str(exc))
        finally:
            if cap: cap.release()
            with self.lock:
                if not self.state['camera'].startswith('错误'): self.state['camera']='关闭'
                self.jpeg=None;self.jpeg_at=0;self.state['candidates']=[]
                self.state['recognition_error']=None
                self.raw_frame=None
                # Keep an already frozen diagnostic frame if the camera fails.
                # The operator can still save it; explicit stop/clear removes it.

    def calibration(self,data):
        if not self.motion_lock.acquire(False): raise ValueError('动作进行中，请等机构停稳再标定')
        try:
            op=data.get('operation')
            if op not in ('height_predict','circular_predict','predict','fine_predict','fine_record','fine_plan'):
                with self.lock: self.fine_trial=None
            if op=='fine_clear':
                with self.lock:
                    self.frozen=None
                    self.frozen_id=None
                    self.frozen_candidates=[]
                    self.frozen_detection_error=None
                return dict(ok=True)
            if op in ('freeze','lens_sample','fiducial_sample','fiducial_ground'):
                with self.lock:
                    if self.raw_frame is None or not self.jpeg_at or time.monotonic()-self.jpeg_at>2:
                        raise ValueError('没有新鲜画面，请先启动相机')
                    frame=self.raw_frame.copy()
                if op=='lens_sample': self.workflow.lens_sample(frame)
                elif op=='fiducial_sample':
                    return self.workflow.fiducial_sample(frame)
                elif op=='fiducial_ground':
                    return self.workflow.fit_fiducial_ground(frame,data.get('origin_x_mm'),data.get('origin_y_mm'),data.get('tag_mm',30))
                else:
                    corrected=self.workflow.correct(frame)
                    ok,jpg=cv2.imencode('.jpg',corrected)
                    if not ok: raise ValueError('冻结画面失败')
                    with self.lock:
                        self.frozen=jpg.tobytes();self.frozen_id=secrets.token_hex(12)
                        self.frozen_candidates=[];self.frozen_detection_error=None
                    candidates=[]
                    # Detect on the same corrected pixels shown to the operator.
                    detection_error=None
                    try:
                        for row in material_candidates(corrected,self.workflow.snapshot().get('height_grasp')):
                            candidates.append(dict(u=float(row['u']),v=float(row['v']),
                                                   r=float(row['r']),color=row['color'],
                                                   quality=float(row['quality'])))
                    except Exception as exc:
                        candidates=[]
                        detection_error=str(exc)[:200]
                        self.event('冻结画面已保存，但圆心识别失败：'+detection_error)
                    with self.lock:
                        self.frozen_candidates=candidates
                        self.frozen_detection_error=detection_error
                        frame_id=self.frozen_id
                    return dict(frame_id=frame_id,candidates=copy.deepcopy(candidates),
                                detection_error=detection_error)
            elif op=='height_predict':
                if data.get('frame_id')!=self.frozen_id or not self.frozen_id:
                    raise ValueError('冻结画面已失效')
                config=self.workflow.snapshot()['height_grasp']
                if not config: raise ValueError('先保存四角与机械参数')
                return height_solve(config,data['u'],data['v'],data.get('height_mm'),
                                    input_undistorted=self.workflow.snapshot()['undistort'])
            elif op=='fine_plan':
                config=self.workflow.snapshot()['height_grasp']
                if not config: raise ValueError('先保存四角与机械参数')
                return fine_grid_plan(config,data.get('height_mm'),
                                      input_undistorted=self.workflow.snapshot()['undistort'])
            elif op=='fine_predict':
                if self.state['vision_mode']!='material':
                    raise ValueError('精细试夹只适用于原料物块模式')
                if data.get('frame_id')!=self.frozen_id or not self.frozen_id:
                    raise ValueError('先冻结画面并点击目标圆心')
                config=self.workflow.snapshot()['height_grasp']
                if not config: raise ValueError('先保存四角与机械参数')
                height=data.get('height_mm')
                if isinstance(height,bool) or not isinstance(height,(int,float)) or not math.isfinite(height):
                    raise ValueError('填写物块顶面离地高度 mm')
                base=height_solve(config,data['u'],data['v'],height,
                                  input_undistorted=self.workflow.snapshot()['undistort'])
                solved=compensated_pose(config,data['u'],data['v'],height,
                                        input_undistorted=self.workflow.snapshot()['undistort'])
                with self.lock: candidates=copy.deepcopy(self.frozen_candidates)
                center_match=match_center(candidates,data['u'],data['v'])
                color=center_match['detected_color']
                trial=dict(id=secrets.token_hex(8),frame_id=self.frozen_id,u=data['u'],v=data['v'],
                           color=color,center_match=center_match,
                           height_mm=height,baseline_x_mm=base['x_mm'],baseline_y_mm=base['y_mm'],
                           x_mm=solved['x_mm'],y_mm=solved['y_mm'],
                           push_mm=round(solved['push_mm'],1),yaw_deg=round(solved['yaw_deg'],1),
                           lift_mm=round(solved['lift_mm']),correction_x_mm=solved['correction_x_mm'],
                           correction_y_mm=solved['correction_y_mm'],verify_lift_done=False)
                with self.lock: self.fine_trial=trial
                return copy.deepcopy(trial)
            elif op=='fine_record':
                with self.lock:
                    trial=copy.deepcopy(self.fine_trial)
                if not trial or data.get('trial_id')!=trial['id']:
                    raise ValueError('试夹目标已失效，请重新选点解算')
                check_fine_record(trial,None,data.get('confirmed'))
                if uart_users(self.port): raise ValueError('串口被占用，无法核对主控实际姿态')
                with serial.Serial(self.port,9600,timeout=.1,exclusive=True) as port:
                    import fcntl,termios
                    fcntl.ioctl(port.fileno(),termios.TIOCEXCL)
                    port.reset_input_buffer()
                    version=request(port,0,'Q',0)
                    if version not in ('RAW GRAB V6','RAW GRAB V7'):
                        raise ValueError('精细记录需要 RAW GRAB V6/V7 主控姿态回报')
                    self.read_raw_v6_pose(port,1,version)
                with self.lock: pose=copy.deepcopy(self.state)
                check_fine_record(trial,pose,data.get('confirmed'))
                config=self.workflow.snapshot()['height_grasp']
                ax,ay=arm_xy_at_pose(config,pose['push_mm'],pose['yaw_deg'])
                residual=math.hypot(ax-trial['baseline_x_mm'],ay-trial['baseline_y_mm'])
                if residual>80: raise ValueError('实测修正超过80mm，请核对所选物块和机械臂位置')
                row=dict(id=trial['id'],u=trial['u'],v=trial['v'],height_mm=trial['height_mm'],
                         predicted_x_mm=trial['baseline_x_mm'],predicted_y_mm=trial['baseline_y_mm'],
                         actual_x_mm=ax,actual_y_mm=ay,push_mm=pose['push_mm'],
                         yaw_deg=pose['yaw_deg'],lift_mm=trial['grip_lift_mm'],
                         verify_lift_mm=pose['lift_mm'])
                matched=trial['center_match']
                circle_row=dict(id=trial['id'],color=trial['color'],height_mm=trial['height_mm'],
                                manual_u=trial['u'],manual_v=trial['v'],**matched)
                count=self.workflow.add_fine_grasp_sample(row,circle_row)
                with self.lock: self.fine_trial=None
                self.event('精细试夹记录：高度%.1f，XY修正%.1f mm，累计%d点'%(trial['height_mm'],residual,count))
                return dict(sample=row,residual_mm=residual,sample_count=count)
            elif op=='fine_remove_last':
                removed=self.workflow.remove_last_fine_grasp_sample()
                self.event('已撤销上一条精细试夹点 U=%.0f V=%.0f'%(removed['u'],removed['v']))
                return dict(removed=removed)
            elif op=='circular_predict':
                if data.get('frame_id')!=self.frozen_id or not self.frozen_id:
                    raise ValueError('冻结画面已失效，请重新冻结并点击目标')
                return self.workflow.circular_solve(
                    data.get('u'),data.get('v'),data.get('target_height_mm',0),
                    data.get('camera_x_mm'),data.get('camera_y_mm'),
                    data.get('camera_height_mm'),data.get('lift_zero_height_mm'),
                    data.get('lift_per_mm'),preview_full_frame=True,
                    grasp_lift_mm=data.get('grasp_lift_mm'))
            elif op=='predict':
                if data.get('frame_id')!=self.frozen_id or not self.frozen_id:
                    raise ValueError('冻结画面已失效，请重新冻结并点击')
                return self.workflow.predict(data.get('u'),data.get('v'))
            elif op=='arm_xy_sample':
                if data.get('frame_id')!=self.frozen_id or not self.frozen_id:
                    raise ValueError('先冻结画面并点击地面靶心')
                return self.workflow.arm_xy_sample(data.get('u'),data.get('v'),
                                                   data.get('push_mm'),data.get('yaw_deg'))
            elif op=='lift_sample':
                return self.workflow.lift_sample(data.get('lift_mm'),data.get('contact_height_mm'))
            elif op=='fit_lens': self.workflow.fit_lens()
            elif op=='fit_fiducial_lens': return self.workflow.fit_fiducial_lens()
            elif op=='fit_arm_xy':
                return self.workflow.fit_arm_xy()
            elif op=='use_plane_for_height_grasp':
                return self.workflow.use_plane_for_height_grasp()
            elif op=='configure_raw_grasp':
                return self.workflow.configure_raw_grasp(
                    data.get('camera_x_mm'),data.get('camera_y_mm'),
                    data.get('camera_height_mm'),data.get('target_height_mm'),
                    data.get('grasp_lift_mm'))
            elif op=='fit_lift':
                return self.workflow.fit_lift()
            else:
                if op=='point' and (not self.frozen_id or data.get('frame_id')!=self.frozen_id):
                    raise ValueError('冻结画面已失效，请重新冻结并点击')
                self.workflow.edit(op,data)
            if op in ('undistort','clear_lens','fit_lens','fit_fiducial_lens'):
                with self.lock:
                    self.frozen=None;self.frozen_id=None;self.frozen_candidates=[]
                    self.frozen_detection_error=None
            self.event('标定操作完成：'+str(op))
            return dict(ok=True)
        finally: self.motion_lock.release()

    def adopt(self,push,lift,yaw,confirmed):
        if confirmed is not True: raise ValueError('请确认现场位置再采用坐标')
        if not all(isinstance(v,int) and not isinstance(v,bool) for v in (push,lift,yaw)):
            raise ValueError('位置必须为整数毫米')
        if not self.motion_lock.acquire(False): raise ValueError('动作进行中，不能改变坐标')
        try:
            with self.lock:
                self.state.update(push_mm=push,lift_mm=lift,yaw_deg=yaw,uncertain=False,error=None)
                if self.fine_trial: self.fine_trial['verify_lift_done']=False
            self.event('人工采用软件坐标：推出%d、升降%d、实际旋转%d°；不移动机构'%(push,lift,yaw))
        finally: self.motion_lock.release()

    def start_job(self,action,value=None):
        if action not in ('placement_push_to','placement_lift_to','placement_yaw_to','station_align','query','pwm_query','push_step','push_to','lift_to','yaw_to','prepare','open','close','grasp','upper','fine_move','fine_grasp','fine_verify','tray_index','raw_unlock','nav_query','nav_x','nav_y','nav_continue','nav_capture','nav_goto_step','nav_goto_target'):
            raise ValueError('动作无效')
        if action.startswith('placement_'):
            if action=='placement_lift_to':
                if isinstance(value,bool) or not isinstance(value,int) or not 0<=value<=135:
                    raise ValueError('升降目标必须为0～135整数毫米')
            else:
                tenth(value,'放置动作目标')
                low,high=(1,PUSH_MAX_MM) if action=='placement_push_to' else (0,360)
                if not low<=value<=high:raise ValueError('放置动作目标超出范围')
        if action=='station_align' and (isinstance(value,bool) or not isinstance(value,int) or value not in (0,1,2)):
            raise ValueError('三圆对正区域必须为粗加工或暂存')
        if action in ('fine_move','fine_grasp','fine_verify'):
            with self.lock: trial=copy.deepcopy(self.fine_trial)
            if not trial or value!=trial['id']:
                raise ValueError('先冻结原料区画面并选点建立试夹目标')
            if self.state['vision_mode']!='material':
                raise ValueError('精细试夹只适用于原料物块模式')
        if action in ('push_step','push_to','yaw_to'):
            tenth(value,'动作值')
        if action=='lift_to' and (not isinstance(value,int) or isinstance(value,bool)):
            raise ValueError('升降机构只支持整数毫米')
        if action=='push_step' and (not -5<=value<=5 or value==0): raise ValueError('前推单步只允许±0.1～5mm')
        if action=='yaw_to' and not 0<=value<=360: raise ValueError('机械臂旋转角必须在0～360度PWM范围内')
        if action=='tray_index' and (isinstance(value,bool) or not isinstance(value,int) or value<1 or value>3):
            raise ValueError('转盘槽位必须为1～3')
        if action=='raw_unlock':
            if value!=1 or isinstance(value,bool): raise ValueError('需要明确确认进入手动标定')
            with self.lock:
                if self.state['push_mm'] is None or self.state['lift_mm'] is None:
                    raise ValueError('先现场确认并采用当前机构坐标')
        if action in ('nav_x','nav_y') and (isinstance(value,bool) or not isinstance(value,int) or not 1<=abs(value)<=10):
            raise ValueError('导航点动单步只允许±1至10mm')
        if action in ('nav_goto_step','nav_goto_target') and (isinstance(value,bool) or not isinstance(value,int) or not 1<=value<=9):
            raise ValueError('目标导航点必须是N1至N9')
        if action in ('nav_x','nav_y','nav_continue','nav_capture','nav_goto_step','nav_goto_target'):
            with self.lock:
                if self.state['version'] not in ('NAV POINT V1','NAV POINT V2') or self.state['nav_node'] is None:
                    raise ValueError('先查询并确认当前导航停车点，再发送点动或继续')
        if not self.motion_lock.acquire(False): raise ValueError('已有动作执行中，未发送新动作')
        with self.lock:
            if self.state['uncertain'] and action not in ('query','pwm_query','nav_query'):
                self.motion_lock.release();raise ValueError('上次动作无应答，先现场确认并重新采用坐标')
            if self.fine_trial and action not in ('query','pwm_query','nav_query'):
                self.fine_trial['verify_lift_done']=False
            self.state.update(busy=True,job=action,error=None)
        self.cancel.clear()
        threading.Thread(target=self.job_worker,args=(action,value),daemon=True).start()

    def read_raw_v6_pose(self,port,sequence,version='RAW GRAB V6'):
        pose=request(port,sequence,'V',0)
        pwm=request(port,sequence+1,'V',1)
        pwm_match=re.fullmatch(r'W(\d{4})Y(\d{3})',pwm)
        if not pwm_match: raise ValueError('机械臂旋转PWM应答无效：'+pwm)
        compare,yaw=map(int,pwm_match.groups())
        if version=='RAW GRAB V7':
            precise=request(port,sequence+2,'V',2)
            precise_match=re.fullmatch(r'T([+-]\d{4})A(\d{4})',precise)
            if not precise_match: raise ValueError('机械臂小数姿态应答无效：'+precise)
            precise_push,precise_yaw=map(int,precise_match.groups())
        if pose=='NOT READY':
            with self.lock:
                self.state.update(push_mm=None,lift_mm=None,yaw_deg=yaw,
                                  arm_yaw_pwm=compare,pose_ready=False,
                                  pose_source='主控PWM/尚未准备',uncertain=False)
            self.event('机械臂尚未建立准备位；旋转PWM=%d，换算角度=%d°'%(compare,yaw))
            return sequence+(3 if version=='RAW GRAB V7' else 2)
        match=re.fullmatch(r'P([+-]\d{3})L(\d{3})Y(\d{3})',pose)
        if not match: raise ValueError('机械臂姿态应答无效：'+pose)
        push,lift,pose_yaw=map(int,match.groups())
        if pose_yaw!=yaw: raise ValueError('机械臂姿态与PWM角度不一致')
        if version=='RAW GRAB V7':
            if abs(push-precise_push/10)>0.6 or abs(yaw-precise_yaw/10)>0.6:
                raise ValueError('整数姿态与高精度PWM回报不一致')
            push=precise_push/10.0;yaw=precise_yaw/10.0
        with self.lock:
            self.state.update(push_mm=push,lift_mm=lift,yaw_deg=yaw,
                              arm_yaw_pwm=compare,pose_ready=True,
                              pose_source='主控回报',uncertain=False)
        self.event('机械臂姿态：推出%.1f mm，升降%d mm，旋转PWM=%d → %.1f°'%(push,lift,compare,yaw))
        return sequence+(3 if version=='RAW GRAB V7' else 2)

    def job_worker(self,action,value):
        try:
            users=uart_users(self.port)
            if users: raise ValueError('串口被占用（PID %s），请等正式视觉自动暂停'%users)
            with serial.Serial(self.port,9600,timeout=.1,exclusive=True) as port:
                import fcntl,termios
                fcntl.ioctl(port.fileno(),termios.TIOCEXCL)
                port.reset_input_buffer()
                try:
                    version=request(port,0,'Q',0)
                except TimeoutError as exc:
                    raise ValueError('查询主控无应答：请确认已烧录 RawGraspDebug.hex（RAW_GRAB_DEBUG_MODE=1），正式比赛固件不响应标定查询；同时检查串口、9600波特率和主控供电') from exc
                if version not in VERSIONS: raise ValueError('主控固件未知：'+version)
                with self.lock: self.state['version']=version
                if action.startswith('nav_') or version.startswith('NAV POINT'):
                    if not version.startswith('NAV POINT'): raise ValueError('导航点动需要NavigationCalibration专用固件')
                    if action in ('nav_goto_step','nav_goto_target') and version!='NAV POINT V2':
                        raise ValueError('指定目标需要新版NavigationCalibration固件NAV POINT V2')
                    if action!='query' and not action.startswith('nav_'): raise ValueError('导航固件不支持抓取机构动作')
                    self.navigation_job(port,action,value);return
                sequence_start=1
                if version in ('RAW GRAB V3','RAW GRAB V4','RAW GRAB V5','RAW GRAB V6','RAW GRAB V7'):
                    alignment=request(port,1,'A',0)
                    if alignment not in ('ALIGN OK','ALIGN VIS','ALIGN RANGE','ALIGN LIMIT','ALIGN PARAM','PAUSE ERROR','CAL MANUAL'):
                        raise ValueError('原料对齐状态应答无效：'+alignment)
                    with self.lock: self.state['raw_alignment']=alignment
                    self.event('原料对齐状态：'+alignment)
                    sequence_start=2
                    if version in ('RAW GRAB V6','RAW GRAB V7'):
                        sequence_start=self.read_raw_v6_pose(port,sequence_start,version)
                    if action=='raw_unlock':
                        if version in ('RAW GRAB V6','RAW GRAB V7'):
                            self.event('V6已处于独立机械臂标定模式，无需解锁');return
                        if alignment=='ALIGN OK': raise ValueError('自动对齐已成功，无需解锁失败标定')
                        result=request(port,sequence_start,'I',1)
                        if result!='DONE': raise ValueError('主控拒绝手动标定：'+result)
                        with self.lock: self.state['raw_alignment']='CAL MANUAL'
                        self.event('已确认手动标定；不移动、不重做准备位，自动对齐仍未验证');return
                    if alignment not in ('ALIGN OK','CAL MANUAL') and action not in ('query','pwm_query','open'):
                        raise ValueError('自动对齐失败：'+alignment+'；先确认姿态后进入手动标定')
                elif action=='raw_unlock': raise ValueError('恢复失败标定需要新版RAW GRAB V3固件')
                if action=='pwm_query':
                    if version not in ('RAW GRAB V4','RAW GRAB V5','RAW GRAB V6','RAW GRAB V7'):raise ValueError('读取夹爪PWM需要RAW GRAB V4以上固件')
                    readings=[request(port,seq,'H',selector) for seq,selector in enumerate(range(3),sequence_start)]
                    if not re.fullmatch(r'P\d{4}E[01]M[0-3]A\d{1,2}',readings[0]) or not re.fullmatch(r'S\d{4}N\d{5}',readings[1]) or readings[2] not in ('TICK0','TICK1'):
                        raise ValueError('夹爪PWM诊断应答无效：'+str(readings))
                    with self.lock:self.state['claw_pwm']=readings
                    self.event('夹爪PWM寄存器：'+' / '.join(readings)+'；寄存器不能证明引脚波形或舵机到位');return
                if action=='query': self.event('主控版本：'+version);return
                if action.startswith('placement_'):
                    with self.lock: pose=copy.deepcopy(self.state);settings=dict(self.settings)
                    field={'placement_lift_to':'lift_mm','placement_push_to':'push_mm',
                           'placement_yaw_to':'yaw_deg'}[action]
                    if pose['pose_ready'] and pose[field] is not None and abs(pose[field]-value)<.05:
                        self.event('放置标定%s已到位，跳过重复指令'%field)
                        return
                    self.event('检查正常速度指令支持：E -1')
                    if version!='RAW GRAB V7' or request(port,sequence_start,'E',-1)!='BULK V1':
                        raise ValueError('正常速度放置动作需要烧录新增 BULK V1 指令的标定固件')
                    if not pose['pose_ready']:raise ValueError('先建立机械臂准备位')
                    if action=='placement_lift_to' and value>settings['lift_max_mm']:
                        raise ValueError('升降目标超出当前软件上限')
                    if action=='placement_yaw_to' and (pose['lift_mm']>=25 or pose['push_mm']>10):
                        raise ValueError('整段旋转前须抬至25mm以下并收臂至10mm内')
                    if action=='placement_push_to' and not settings['ready_push_mm']-settings['push_limit_mm']<=value<=settings['ready_push_mm']+settings['push_limit_mm']:
                        raise ValueError('推出目标超出当前软范围')
                    commands=[]
                    if action=='placement_lift_to':commands=[('M',value)]
                    else:
                        whole,fraction=divmod(tenth(value,'目标'),10)
                        commands=[('E',fraction),('N' if action=='placement_push_to' else 'Z',whole)]
                    for seq,(op,number) in enumerate(commands,sequence_start+1):
                        if self.cancel.is_set():return
                        self.event('发送正常速度指令：%s %s'%(op,number))
                        try:
                            result=request(port,seq,op,number)
                        except TimeoutError:
                            with self.lock:self.state.update(uncertain=True,pose_ready=False)
                            raise
                        if result!='DONE':
                            with self.lock:self.state.update(uncertain=True,pose_ready=False)
                            raise ValueError('正常速度动作未完成：'+result)
                    self.read_raw_v6_pose(port,sequence_start+1+len(commands),version)
                    self.event('放置标定整段动作完成，使用正式速度')
                    return
                if action=='station_align':
                    if version!='RAW GRAB V7' or request(port,sequence_start,'K',0)!='STATION V1':
                        raise ValueError('三圆对正需要重新烧录新增 K 指令的 RAW GRAB V7 固件')
                    if value==0:return
                    with self.lock:
                        pose=copy.deepcopy(self.state)
                        target=(self.settings['center_u'],self.settings['center_v'])
                    if not pose['pose_ready'] or pose['lift_mm']!=0 or pose['push_mm']>10:
                        raise ValueError('三圆对正前请抬起夹爪并收臂至10mm内')
                    if not self.camera_thread or not self.camera_thread.is_alive():
                        raise ValueError('三圆对正需要先开启实时相机')
                    config=self.workflow.snapshot()['height_grasp']
                    def get_frame(previous):
                        with self.lock:
                            if self.native_frame is None or self.native_sequence==previous:return None
                            return self.native_frame.copy(),self.native_sequence,self.native_at
                    def on_command(stream,command):
                        result=respond_station(stream,command,get_frame,config,target,self.cancel)
                        self.event('三圆%s识别：%s'%('细定位' if command in ('8','0') else '连线与粗定位',
                                   '未检出稳定圆心' if result is None else 'U=%.1f V=%.1f'%(result['u'],result['v'])))
                    result=request(port,sequence_start+1,'K',value,timeout=110,on_command=on_command)
                    with self.lock:self.state['station_alignment']=result
                    if result!='ALIGN OK':raise ValueError('三圆未对正：'+result+'；可在当前位置重试')
                    self.event('三圆对正完成，使用正式流程速度；可继续转盘取料和试放')
                    return
                with self.lock: pose=copy.deepcopy(self.state);settings=dict(self.settings)
                if action=='tray_index':
                    if version!='RAW GRAB V7': raise ValueError('转盘标定点动需要新 RAW GRAB V7 标定固件')
                    if not pose['pose_ready'] or pose['lift_mm']!=0 or pose['push_mm']>10:
                        raise ValueError('转盘只能在机械臂升降0mm且滑台收回到10mm内时转动')
                    try:
                        result=request(port,sequence_start,'J',value)
                    except TimeoutError:
                        with self.lock: self.state.update(uncertain=True,pose_ready=False)
                        raise
                    self.event('转盘槽位%d → %s'%(value,result))
                    if result!='DONE':
                        with self.lock: self.state.update(uncertain=True,pose_ready=False)
                        raise ValueError('转盘未完成移动：'+result)
                    self.read_raw_v6_pose(port,sequence_start+1,version)
                    return
                if action in ('fine_move','fine_grasp','fine_verify') and version not in ('RAW GRAB V6','RAW GRAB V7'):
                    raise ValueError('精细试夹需要 RAW GRAB V6/V7 主控姿态回报')
                if version in ('RAW GRAB V6','RAW GRAB V7') and not pose['pose_ready'] and action not in ('prepare','open'):
                    raise ValueError('机械臂尚未建立坐标基准，请先执行“转到夹取准备位”')
                if action=='push_to' and not version.startswith('RAW GRAB'):
                    raise ValueError('指定前推位置需要RawGraspDebug固件；当前只能相对点动')
                # 前推可以在当前已知升降高度下执行；仅下抓动作仍要求升降处于0。
                # 这样标定时无需为了改变平面位置反复回零升降机构。
                if action in ('lift_to','grasp','upper') and pose['lift_mm'] is None:
                    raise ValueError('升降位置未知，先现场确认并采用坐标')
                if action=='yaw_to' and pose['yaw_deg'] is None:
                    raise ValueError('旋转角未知，先现场确认并采用当前旋转角')
                max_lift=135 if version.startswith('RAW GRAB') else 50
                max_lift=min(max_lift,settings['lift_max_mm'])
                if action in ('lift_to','grasp','upper') and version not in ('CAL PUSH V4','RAW GRAB V1','RAW GRAB V2','RAW GRAB V3','RAW GRAB V4','RAW GRAB V5','RAW GRAB V6','RAW GRAB V7'):
                    raise ValueError('当前固件不支持独立升降')
                commands=[]
                verify_target=None
                precise=version=='RAW GRAB V7'
                if action=='push_step':
                    if pose['push_mm'] is not None and not 0<=pose['push_mm']+value<=PUSH_MAX_MM:
                        raise ValueError('前推绝对目标必须在0～190mm')
                    if precise: commands=[('f',tenth(value,'前推单步'))]
                    elif value==int(value): commands=[('F',int(value))]
                    else: raise ValueError('小数推出动作需要 RAW GRAB V7 固件')
                elif action=='push_to':
                    if pose['push_mm'] is None: raise ValueError('前推软件坐标未知，先确认准备位')
                    if not 0<=value<=PUSH_MAX_MM: raise ValueError('前推绝对目标必须在0～190mm')
                    if not settings['ready_push_mm']-settings['push_limit_mm']<=value<=settings['ready_push_mm']+settings['push_limit_mm']:
                        raise ValueError('前推目标超出网页软范围；STM32也有独立限位')
                    commands=push_commands(pose['push_mm'],value,precise)
                elif action in ('lift_to','grasp','upper'):
                    target=settings['grab_height_mm'] if action=='grasp' else (0 if action=='upper' else value)
                    if not 0<=target<=max_lift: raise ValueError('当前固件升降最大%dmm'%max_lift)
                    if action=='grasp' and pose['lift_mm']!=0: raise ValueError('下抓测试请先升回0')
                    if action in ('grasp','upper'): commands.append(('O',0))
                    current=pose['lift_mm']
                    while current!=target:
                        current+=max(-10,min(10,target-current));commands.append(('D',current))
                    if action=='grasp': commands.append(('C',0))
                elif action=='yaw_to':
                    if not (version.startswith('RAW GRAB') or version.startswith('CAL PUSH')):
                        raise ValueError('当前固件不支持独立旋转')
                    commands=yaw_commands(pose['yaw_deg'],value,precise)
                elif action=='fine_move':
                    with self.lock: trial=copy.deepcopy(self.fine_trial)
                    if not trial or value!=trial['id']: raise ValueError('试夹目标已失效')
                    if pose['push_mm'] is None or pose['lift_mm'] is None or pose['yaw_deg'] is None:
                        raise ValueError('先执行机械臂准备位')
                    if not 0<=trial['push_mm']<=PUSH_MAX_MM:
                        raise ValueError('目标推出必须在0～190mm')
                    if not settings['ready_push_mm']-settings['push_limit_mm']<=trial['push_mm']<=settings['ready_push_mm']+settings['push_limit_mm']:
                        raise ValueError('目标推出超出网页软范围')
                    commands=[('O',0)]
                    current=pose['lift_mm']
                    while current!=0:
                        current+=max(-10,min(10,-current));commands.append(('D',current))
                    ready=settings['ready_push_mm']
                    commands+=push_commands(pose['push_mm'],ready,precise)
                    commands+=yaw_commands(pose['yaw_deg'],trial['yaw_deg'],precise)
                    commands+=push_commands(ready,trial['push_mm'],precise)
                elif action=='fine_grasp':
                    with self.lock: trial=copy.deepcopy(self.fine_trial)
                    if not trial or value!=trial['id']: raise ValueError('试夹目标已失效')
                    # The operator may refine push/yaw after the predicted move.
                    # Grasp at the MCU-reported final pose; the 20 mm lift and
                    # explicit confirmation later decide whether to save it.
                    if not 0<=trial['lift_mm']<=max_lift: raise ValueError('试夹下降量超出机械范围')
                    if pose['lift_mm'] is None or not 0<=pose['lift_mm']<=max_lift:
                        raise ValueError('当前升降姿态无效，请先查询主控')
                    if pose['lift_mm']:
                        if pose['lift_mm']<20:
                            raise ValueError('手动下降量不足20mm，无法上移验证；请先调整升降位置')
                        # A manually chosen grip height is already physically in
                        # place. Never overwrite it with the predicted lift.
                        commands=[] if pose['claw']=='闭爪' else [('C',0)]
                    else:
                        commands=[('O',0)]
                        current=0
                        while current!=trial['lift_mm']:
                            current+=max(-10,min(10,trial['lift_mm']-current));commands.append(('D',current))
                        commands.append(('C',0))
                    self.event('按主控实际姿态试夹：推出%.1f mm，旋转%.1f°，下降%d mm；预测为%.1f mm、%.1f°、%d mm'%(
                        pose['push_mm'],pose['yaw_deg'],pose['lift_mm'] or trial['lift_mm'],
                        trial['push_mm'],trial['yaw_deg'],trial['lift_mm']))
                elif action=='fine_verify':
                    with self.lock: trial=copy.deepcopy(self.fine_trial)
                    if not trial or value!=trial['id']: raise ValueError('试夹目标已失效')
                    commands,verify_target=fine_verify_commands(pose)
                elif action=='prepare':
                    if version.startswith('CAL PUSH'):
                        commands=[('P',0)]
                    elif version in ('RAW GRAB V5','RAW GRAB V6','RAW GRAB V7'):
                        commands=[('P',0)]
                    elif version.startswith('RAW GRAB'):
                        if pose['push_mm'] is None or pose['lift_mm'] is None or pose['yaw_deg'] is None:
                            raise ValueError('准备位需要已确认的推出、升降和旋转坐标')
                        commands=[('O',0)]
                        current_lift=pose['lift_mm']
                        while current_lift!=0:
                            current_lift+=max(-10,min(10,-current_lift));commands.append(('D',current_lift))
                        current_push=pose['push_mm'];target_push=settings['ready_push_mm']
                        while current_push!=target_push:
                            step=max(-5,min(5,target_push-current_push));commands.append(('F',step));current_push+=step
                        current_yaw=pose['yaw_deg'];target_yaw=int(round(settings['yaw_actual_deg']))
                        while current_yaw!=target_yaw:
                            current_yaw+=max(-5,min(5,target_yaw-current_yaw));commands.append(('R',current_yaw))
                    else: raise ValueError('当前固件不支持夹取准备位')
                elif action=='open': commands=[('O',0)]
                elif action=='close': commands=[('C',0)]
                if sequence_start+len(commands)+(3 if version=='RAW GRAB V7' else 2 if version=='RAW GRAB V6' else 0)>100:
                    raise ValueError('动作距离过大，单次串口序列不足；请先手动移近再试')
                for seq,(op,number) in enumerate(commands,sequence_start):
                    if self.cancel.is_set(): self.event('已取消后续步骤，保持最后应答位置');break
                    if seq>99: raise ValueError('动作序列过长')
                    self.event('发送 %s %+d'%(op,number))
                    try:
                        result=request(port,seq,op,number)
                    except TimeoutError:
                        with self.lock:
                            self.state['uncertain']=True
                            if version in ('RAW GRAB V6','RAW GRAB V7'): self.state['pose_ready']=False
                            if op in ('F','f'): self.state['push_mm']=None
                            if op=='D': self.state['lift_mm']=None
                            if op in ('R','r','P'): self.state['yaw_deg']=None
                            if op=='P': self.state.update(push_mm=None,lift_mm=None)
                            if op in ('O','C'): self.state['claw']='未知'
                        raise
                    self.event('%s %+d → %s'%(op,number,result))
                    if result!='DONE': raise ValueError('主控拒绝动作：'+result)
                    with self.lock:
                        if version not in ('RAW GRAB V6','RAW GRAB V7'):
                            if op=='F' and self.state['push_mm'] is not None: self.state['push_mm']+=number
                            if op=='D': self.state['lift_mm']=number
                            if op=='R': self.state['yaw_deg']=number
                            if op=='P': self.state.update(push_mm=40,lift_mm=0,yaw_deg=180,claw='开爪')
                        if op=='O': self.state['claw']='开爪'
                        if op=='C': self.state['claw']='闭爪'
                else:
                    if version in ('RAW GRAB V6','RAW GRAB V7'):
                        self.read_raw_v6_pose(port,sequence_start+len(commands),version)
                    if action=='fine_verify':
                        with self.lock:
                            actual=copy.deepcopy(self.state)
                            if (actual['lift_mm']!=verify_target or
                                    actual['push_mm']!=pose['push_mm'] or
                                    actual['yaw_deg']!=pose['yaw_deg'] or
                                    actual['claw']!='闭爪'):
                                raise ValueError('上移后主控姿态不符，不能确认夹取')
                            if not self.fine_trial or self.fine_trial['id']!=value:
                                raise ValueError('试夹目标已失效')
                            self.fine_trial.update(verify_lift_done=True,
                                grip_lift_mm=pose['lift_mm'],verify_lift_mm=actual['lift_mm'],
                                verify_push_mm=actual['push_mm'],verify_yaw_deg=actual['yaw_deg'])
                        self.event('已上移20mm；请现场确认物块悬空仍被夹住，再记录实测点')
                    self.event('动作序列完成；主控状态已回读')
        except Exception as exc:
            with self.lock: self.state['error']=str(exc)
            self.event('未继续发送：'+str(exc))
        finally:
            with self.lock: self.state.update(busy=False,job=None)
            self.motion_lock.release()

    def navigation_job(self,port,action,value):
        with self.lock: expected_node=self.state['nav_node']
        def position(seq):
            try:
                result=request(port,seq,'A',0)
                match=re.fullmatch(r'N(0[1-9])([+-]\d{3})([+-]\d{3})',result)
                if not match: raise ValueError('导航位置应答无效：'+result)
            except (TimeoutError,ValueError):
                with self.lock: self.state.update(uncertain=True,nav_node=None,nav_trim=None)
                raise
            node,x,y=map(int,match.groups())
            with self.lock: self.state.update(nav_node=node,nav_trim=[x,y])
            self.event('导航停车N%d，世界轴补偿X=%d Y=%d'%(node,x,y))
            return node,x,y
        node,x,y=position(1)
        if action in ('query','nav_query'):
            with self.lock:
                self.state['uncertain']=False
                target=self.state['nav_target']
            if node==target: self.event('已查询确认到达指定目标N%d，等待新的目标指令'%node)
            return
        if expected_node is None or node!=expected_node:
            with self.lock: self.state.update(nav_node=None,nav_trim=None)
            raise ValueError('导航停车点发生变化，本次未移动；请重新查询并现场确认')
        if action=='nav_capture':
            self.navigation.adopt_trim(node,x,y)
            self.event('已保存N%d补偿；导出navigation_config.h并重新烧录后应用'%node);return
        op={'nav_continue':'E','nav_x':'X','nav_y':'Y','nav_goto_step':'J','nav_goto_target':'K'}[action]
        if self.cancel.is_set(): return
        try: result=request(port,2,op,0 if op=='E' else value)
        except TimeoutError:
            with self.lock: self.state.update(uncertain=True,nav_node=None,nav_trim=None)
            raise
        if result=='AT TARGET' and op in ('J','K'):
            with self.lock: self.state.update(nav_target=value,nav_stop_mode=op)
            self.event('当前已在目标N%d，没有移动；旧标定路线已替换'%value);return
        if result not in ('DONE','ACCEPTED'): raise ValueError('主控拒绝导航动作：'+result)
        if op in ('E','J','K'):
            with self.lock:
                self.state.update(nav_node=None,nav_trim=None)
                if op in ('J','K'): self.state.update(nav_target=value,nav_stop_mode=op)
            self.event('主控已接受导航移动；尚未确认到达，等停车后查询；无自动重试')
        else: position(3)


class Server(ThreadingMixIn,HTTPServer):
    daemon_threads=True
    allow_reuse_address=True


class Handler(BaseHTTPRequestHandler):
    def send(self,status,data,kind='application/json; charset=utf-8',extra=None):
        if not isinstance(data,bytes): data=data.encode('utf-8')
        self.send_response(status);self.send_header('Content-Type',kind)
        self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        for key,value in (extra or {}).items(): self.send_header(key,value)
        self.end_headers();self.wfile.write(data)

    def do_GET(self):
        path=urlparse(self.path).path
        panel=self.server.panel
        try:
            if path=='/':
                page=Path(__file__).with_name('fine_calibration.html').read_text(encoding='utf-8').replace('__TOKEN__',panel.token)
                self.send(200,page,'text/html; charset=utf-8')
            elif path=='/color-threshold':
                page=Path(__file__).with_name('color_threshold.html').read_text(encoding='utf-8').replace('__TOKEN__',panel.token)
                self.send(200,page,'text/html; charset=utf-8')
            elif path=='/color_threshold_ui.js':
                self.send(200,Path(__file__).with_name('color_threshold_ui.js').read_text(encoding='utf-8'),'text/javascript; charset=utf-8')
            elif path=='/advanced':
                page=Path(__file__).with_name('calibration_web.html').read_text(encoding='utf-8').replace('__TOKEN__',panel.token)
                self.send(200,page,'text/html; charset=utf-8')
            elif path=='/placement':
                page=Path(__file__).with_name('placement_calibration.html').read_text(encoding='utf-8').replace('__TOKEN__',panel.token)
                self.send(200,page,'text/html; charset=utf-8')
            elif path=='/placement_calibration_ui.js':
                self.send(200,Path(__file__).with_name('placement_calibration_ui.js').read_text(encoding='utf-8'),'text/javascript; charset=utf-8')
            elif path=='/fine_calibration_ui.js':
                self.send(200,Path(__file__).with_name('fine_calibration_ui.js').read_text(encoding='utf-8'),'text/javascript; charset=utf-8')
            elif path=='/api/state': self.send(200,json.dumps(panel.snapshot(),ensure_ascii=False))
            elif path=='/calibration_ui.js':
                self.send(200,Path(__file__).with_name('calibration_ui.js').read_text(encoding='utf-8'),'text/javascript; charset=utf-8')
            elif path=='/navigation_ui.js':
                self.send(200,Path(__file__).with_name('navigation_ui.js').read_text(encoding='utf-8'),'text/javascript; charset=utf-8')
            elif path=='/snapshot.jpg':
                with panel.lock: frozen=panel.frozen
                self.send(200,frozen,'image/jpeg') if frozen else self.send(404,'{}')
            elif path=='/threshold-preview.jpg':
                query=parse_qs(urlparse(self.path).query)
                preview=panel.threshold_preview(query.get('color',[''])[0],
                                                group=query.get('group',['material'])[0])
                self.send(200,preview,'image/jpeg')
            elif path.startswith('/captures/'):
                filename=path.rsplit('/',1)[-1]
                if not re.match(r'^[0-9]{8}-[0-9]{6}-[a-f0-9]{6}\.(jpg|json)$',filename):
                    self.send(404,'{}');return
                target=panel.capture_dir/filename
                if target.is_file():
                    kind='image/jpeg' if filename.endswith('.jpg') else 'application/json; charset=utf-8'
                    self.send(200,target.read_bytes(),kind,
                              {'Content-Disposition':'attachment; filename="'+filename+'"'})
                else: self.send(404,'{}')
            elif path=='/download/calibration.json':
                self.send(200,json.dumps(panel.workflow.snapshot(),ensure_ascii=False,indent=2),'application/json',
                          {'Content-Disposition':'attachment; filename="calibration_workflow.json"'})
            elif path=='/download/raw_height_config.h':
                config=panel.workflow.snapshot()['height_grasp']
                if not config: raise ValueError('先保存实测四角与机械参数')
                self.send(200,height_header(config),'text/plain; charset=utf-8',
                          {'Content-Disposition':'attachment; filename="raw_height_config.h"'})
            elif path=='/download/navigation_config.h':
                self.send(200,panel.navigation.header(),'text/plain; charset=utf-8',
                          {'Content-Disposition':'attachment; filename="navigation_config.h"'})
            elif path=='/download/navigation.json':
                self.send(200,json.dumps(panel.navigation.snapshot()['config'],indent=2),'application/json',
                          {'Content-Disposition':'attachment; filename="navigation_calibration.json"'})
            elif path=='/download/placement_config.h':
                self.send(200,placement_header(panel.placement.snapshot()),'text/plain; charset=utf-8',
                          {'Content-Disposition':'attachment; filename="placement_config.h"'})
            elif path=='/download/placement_calibration.json':
                self.send(200,json.dumps(panel.placement.snapshot(),ensure_ascii=False,indent=2),'application/json',
                          {'Content-Disposition':'attachment; filename="placement_calibration.json"'})
            elif path=='/download/calibration-kit.pdf':
                target=Path(__file__).with_name('calibration_kit.pdf')
                if not target.exists(): target=Path(__file__).resolve().parents[1]/'output/pdf/fiducial_calibration_kit.pdf'
                self.send(200,target.read_bytes(),'application/pdf') if target.exists() else self.send(404,json.dumps({'error':'请上传calibration_kit.pdf'}))
            elif path=='/download/raw_grab_config.h':
                self.send(200,render_header(panel.snapshot()['settings']),'text/plain; charset=utf-8',
                          {'Content-Disposition':'attachment; filename="raw_grab_config.h"'})
            elif path=='/download/settings.json':
                self.send(200,json.dumps(panel.snapshot()['settings'],indent=2),'application/json',
                          {'Content-Disposition':'attachment; filename="raw_calibration_settings.json"'})
            elif path=='/stream':
                self.send_response(200);self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control','no-store');self.end_headers()
                while True:
                    with panel.lock: jpg=panel.jpeg;active=panel.camera_thread and panel.camera_thread.is_alive()
                    if jpg:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(jpg)).encode()+b'\r\n\r\n'+jpg+b'\r\n')
                    elif not active: break
                    time.sleep(.15)
            else: self.send(404,'{}')
        except (BrokenPipeError,ConnectionResetError): pass
        except (ValueError,OSError) as exc:
            self.send(409,json.dumps({'error':str(exc)},ensure_ascii=False))

    def do_POST(self):
        panel=self.server.panel
        if self.headers.get('X-Calibration-Token')!=panel.token:
            self.send(403,json.dumps({'error':'请求令牌无效'}));return
        if self.headers.get('Content-Type','').split(';')[0]!='application/json':
            self.send(415,'{}');return
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<size<=8192: raise ValueError('请求大小无效')
            data=json.loads(self.rfile.read(size).decode('utf-8'))
            if not isinstance(data,dict): raise ValueError('请求无效')
            path=urlparse(self.path).path
            if path=='/api/calibration':
                self.send(200,json.dumps(panel.calibration(data),ensure_ascii=False));return
            elif path=='/api/color-threshold':
                self.send(200,json.dumps(panel.color_threshold(data),ensure_ascii=False));return
            elif path=='/api/color-preview':
                self.send(200,panel.threshold_preview(data.get('color'),data.get('bands'),data.get('group','material')),'image/jpeg');return
            elif path=='/api/failure-capture':
                self.send(200,json.dumps(panel.save_failed_frame(data),ensure_ascii=False));return
            elif path=='/api/placement':
                self.send(200,json.dumps(panel.save_placement_pose(data),ensure_ascii=False));return
            elif path=='/api/navigation':
                if not panel.motion_lock.acquire(False): raise ValueError('动作期间不能修改导航配置')
                try: panel.navigation.save(data)
                finally: panel.motion_lock.release()
                panel.event('导航配置已保存；导出头文件并重新烧录后生效')
            elif path=='/api/settings': panel.save_settings(data)
            elif path=='/api/vision-mode': panel.set_vision_mode(data.get('mode'))
            elif path=='/api/camera':
                if data.get('start') is True: panel.start_camera()
                elif data.get('start') is False: panel.stop_camera()
                else: raise ValueError('相机操作无效')
            elif path=='/api/adopt': panel.adopt(data.get('push_mm'),data.get('lift_mm'),data.get('yaw_deg'),data.get('confirmed'))
            elif path=='/api/action': panel.start_job(data.get('action'),data.get('value'))
            elif path=='/api/cancel': panel.cancel.set()
            else: self.send(404,'{}');return
            self.send(200,'{"ok":true}')
        except (ValueError,KeyError) as exc: self.send(409,json.dumps({'error':str(exc)},ensure_ascii=False))
        except Exception as exc: self.send(500,json.dumps({'error':str(exc)},ensure_ascii=False))

    def log_message(self,*args): pass


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host',default='0.0.0.0')
    parser.add_argument('--http-port',type=int,default=8888)
    parser.add_argument('--serial-port',default='/dev/ttyUSB0')
    parser.add_argument('--settings',default=str(Path(__file__).with_name('raw_calibration_settings.json')))
    args=parser.parse_args()
    server=Server((args.host,args.http_port),Handler)
    server.panel=Panel(args.settings,args.serial_port)
    def stop_server(signum, frame):
        # shutdown() must run outside the serve_forever thread. Cancel only
        # future steps; let the currently issued command finish its reply.
        server.panel.cancel.set()
        threading.Thread(target=server.shutdown,daemon=True).start()
    signal.signal(signal.SIGTERM,stop_server)
    signal.signal(signal.SIGINT,stop_server)
    print('Calibration web listening on port %d; camera/motors idle until requested'%args.http_port,flush=True)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        server.panel.cancel.set()
        server.panel.stop_camera()
        if server.panel.motion_lock.acquire(timeout=35):
            server.panel.motion_lock.release()
        server.server_close()


if __name__=='__main__': main()
