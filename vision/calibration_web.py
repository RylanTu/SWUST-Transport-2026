"""Jetson LAN calibration panel. Python3.6+, existing OpenCV/pyserial only."""
import argparse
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
from urllib.parse import urlparse

import cv2
import serial
from recognition import open_camera, working_frame, material_top_circles
from mechanical_calibration_client import request
from calibration_workflow import Workflow
from navigation_calibration import Navigation
from height_grasp import header as height_header, solve as height_solve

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
    'ready_push_mm': (40,-999,999,True,'RAW_DEBUG_READY_PUSH_MM'),
    'grab_height_mm': (37,1,135,True,'RAW_DEBUG_GRAB_HEIGHT_MM'),
    'lift_max_mm': (135,1,135,True,'RAW_DEBUG_LIFT_MAX_MM'),
    'push_limit_mm': (999,0,999,True,'RAW_DEBUG_PUSH_LIMIT_MM'),
    'yaw_actual_deg': (180,0,360,False,None),
    'push_pulses_per_mm': (25.465,1,200,False,'RAW_DEBUG_PUSH_PULSES_PER_MM'),
}
VERSIONS = ('CAL READY','CAL PUSH V2','CAL PUSH V3','CAL PUSH V4','RAW GRAB V1','RAW GRAB V2','RAW GRAB V3','RAW GRAB V4','RAW GRAB V5','RAW GRAB V6','NAV POINT V1','NAV POINT V2')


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
    rows.append('#define RAW_DEBUG_YAW_COMMAND_DEG %.6ff'%(s['yaw_actual_deg']+7.9))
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
        self.motion_lock=threading.Lock()
        self.cancel=threading.Event()
        self.token=secrets.token_urlsafe(24)
        self.settings=validate_settings({})
        if self.settings_path.exists():
            self.settings=validate_settings(json.loads(self.settings_path.read_text()))
        self.state=dict(version=None,busy=False,job=None,error=None,uncertain=False,
                        push_mm=None,lift_mm=None,yaw_deg=None,claw='未知',events=[],camera='关闭',candidates=[])
        self.camera_stop=threading.Event()
        self.camera_thread=None
        self.jpeg=None
        self.jpeg_at=0
        self.raw_frame=None
        self.frozen=None
        self.frozen_id=None
        self.workflow=Workflow(self.settings_path.with_name('calibration_workflow.json'))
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
            data['navigation']=self.navigation.snapshot()
            return data

    def save_settings(self,changes):
        with self.lock:
            updated=validate_settings(changes,self.settings)
            self.settings_path.parent.mkdir(parents=True,exist_ok=True)
            temporary=self.settings_path.with_suffix('.tmp')
            temporary.write_text(json.dumps(updated,ensure_ascii=False,indent=2)+'\n')
            temporary.replace(self.settings_path)
            self.settings=updated
        self.event('参数已保存；网页预览即时更新，STM32需导出配置后重新烧录')

    def start_camera(self):
        if uart_users(self.port):
            raise ValueError('正式视觉或其他程序正在使用串口，请等自动对齐并暂停后再开预览')
        with self.lock:
            if self.camera_thread and self.camera_thread.is_alive(): return
            self.camera_stop.clear()
            self.state.update(camera='启动中',error=None)
            self.camera_thread=threading.Thread(target=self.camera_worker,daemon=True)
            self.camera_thread.start()

    def stop_camera(self):
        self.camera_stop.set()
        if self.camera_thread: self.camera_thread.join(timeout=3)

    def camera_worker(self):
        cap=None
        try:
            cap=open_camera('csi:0',group='material')
            if not cap.isOpened(): raise RuntimeError('相机打开失败')
            with self.lock: self.state['camera']='实时预览'
            while not self.camera_stop.is_set():
                ok,native=cap.read()
                if not ok: raise RuntimeError('相机读取失败')
                raw=working_frame(native)
                with self.lock: self.raw_frame=raw.copy()
                frame=self.workflow.correct(raw)
                with self.lock: s=dict(self.settings)
                rows=[]
                for candidate in material_top_circles(frame):
                    u,v,r=candidate['u'],candidate['v'],candidate['r']
                    rows.append(dict(u=round(u,1),v=round(v,1),r=round(r,1),color=candidate['color'],
                                     du=round(u-s['center_u'],1),dv=round(v-s['center_v'],1)))
                    cv2.circle(frame,(round(u),round(v)),round(r),(0,230,130),2)
                cv2.line(frame,(round(s['center_u']),0),(round(s['center_u']),479),(0,220,255),1)
                cv2.line(frame,(0,round(s['center_v'])),(639,round(s['center_v'])),(0,220,255),1)
                cv2.rectangle(frame,(0,0),(639,479),(255,130,0),1)
                cv2.putText(frame,'target U %.1f V %.1f'%(s['center_u'],s['center_v']),(12,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,220,255),1)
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
                self.raw_frame=None

    def calibration(self,data):
        if not self.motion_lock.acquire(False): raise ValueError('动作进行中，请等机构停稳再标定')
        try:
            op=data.get('operation')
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
                    return dict(frame_id=self.frozen_id)
            elif op=='height_predict':
                if data.get('frame_id')!=self.frozen_id or not self.frozen_id:
                    raise ValueError('冻结画面已失效')
                config=self.workflow.snapshot()['height_grasp']
                if not config: raise ValueError('先保存四角与机械参数')
                return height_solve(config,data['u'],data['v'],data.get('height_mm'),
                                    input_undistorted=self.workflow.snapshot()['undistort'])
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
            elif op=='fit_arm_xy': return self.workflow.fit_arm_xy()
            elif op=='use_plane_for_height_grasp': return self.workflow.use_plane_for_height_grasp()
            elif op=='configure_raw_grasp':
                return self.workflow.configure_raw_grasp(
                    data.get('camera_x_mm'),data.get('camera_y_mm'),
                    data.get('camera_height_mm'),data.get('target_height_mm'),
                    data.get('grasp_lift_mm'))
            elif op=='fit_lift': return self.workflow.fit_lift()
            else:
                if op=='point' and (not self.frozen_id or data.get('frame_id')!=self.frozen_id):
                    raise ValueError('冻结画面已失效，请重新冻结并点击')
                self.workflow.edit(op,data)
            if op in ('undistort','clear_lens','fit_lens','fit_fiducial_lens'):
                with self.lock: self.frozen=None;self.frozen_id=None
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
            self.event('人工采用软件坐标：推出%d、升降%d、实际旋转%d°；不移动机构'%(push,lift,yaw))
        finally: self.motion_lock.release()

    def start_job(self,action,value=None):
        if action not in ('query','pwm_query','push_step','push_to','lift_to','yaw_to','prepare','open','close','grasp','upper','raw_unlock','nav_query','nav_x','nav_y','nav_continue','nav_capture','nav_goto_step','nav_goto_target'):
            raise ValueError('动作无效')
        if action in ('push_step','push_to','lift_to','yaw_to'):
            if not isinstance(value,int) or isinstance(value,bool): raise ValueError('动作值必须是整数')
        if action=='push_step' and (not -5<=value<=5 or value==0): raise ValueError('前推单步只允许±1～5mm')
        if action=='yaw_to' and not 0<=value<=360: raise ValueError('机械臂旋转角必须在0～360度PWM范围内')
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
            self.state.update(busy=True,job=action,error=None)
        self.cancel.clear()
        threading.Thread(target=self.job_worker,args=(action,value),daemon=True).start()

    def read_raw_v6_pose(self,port,sequence):
        pose=request(port,sequence,'V',0)
        pwm=request(port,sequence+1,'V',1)
        pwm_match=re.fullmatch(r'W(\d{4})Y(\d{3})',pwm)
        if not pwm_match: raise ValueError('机械臂旋转PWM应答无效：'+pwm)
        compare,yaw=map(int,pwm_match.groups())
        if pose=='NOT READY':
            with self.lock:
                self.state.update(push_mm=None,lift_mm=None,yaw_deg=yaw,
                                  arm_yaw_pwm=compare,pose_ready=False,
                                  pose_source='主控PWM/尚未准备',uncertain=False)
            self.event('机械臂尚未建立准备位；旋转PWM=%d，换算角度=%d°'%(compare,yaw))
            return sequence+2
        match=re.fullmatch(r'P([+-]\d{3})L(\d{3})Y(\d{3})',pose)
        if not match: raise ValueError('机械臂姿态应答无效：'+pose)
        push,lift,pose_yaw=map(int,match.groups())
        if pose_yaw!=yaw: raise ValueError('机械臂姿态与PWM角度不一致')
        with self.lock:
            self.state.update(push_mm=push,lift_mm=lift,yaw_deg=yaw,
                              arm_yaw_pwm=compare,pose_ready=True,
                              pose_source='主控回报',uncertain=False)
        self.event('机械臂姿态：推出%d mm，升降%d mm，旋转PWM=%d → %d°'%(push,lift,compare,yaw))
        return sequence+2

    def job_worker(self,action,value):
        try:
            users=uart_users(self.port)
            if users: raise ValueError('串口被占用（PID %s），请等正式视觉自动暂停'%users)
            with serial.Serial(self.port,9600,timeout=.1,exclusive=True) as port:
                import fcntl,termios
                fcntl.ioctl(port.fileno(),termios.TIOCEXCL)
                port.reset_input_buffer()
                version=request(port,0,'Q',0)
                if version not in VERSIONS: raise ValueError('主控固件未知：'+version)
                with self.lock: self.state['version']=version
                if action.startswith('nav_') or version.startswith('NAV POINT'):
                    if not version.startswith('NAV POINT'): raise ValueError('导航点动需要NavigationCalibration专用固件')
                    if action in ('nav_goto_step','nav_goto_target') and version!='NAV POINT V2':
                        raise ValueError('指定目标需要新版NavigationCalibration固件NAV POINT V2')
                    if action!='query' and not action.startswith('nav_'): raise ValueError('导航固件不支持抓取机构动作')
                    self.navigation_job(port,action,value);return
                sequence_start=1
                if version in ('RAW GRAB V3','RAW GRAB V4','RAW GRAB V5','RAW GRAB V6'):
                    alignment=request(port,1,'A',0)
                    if alignment not in ('ALIGN OK','ALIGN VIS','ALIGN RANGE','ALIGN LIMIT','ALIGN PARAM','PAUSE ERROR','CAL MANUAL'):
                        raise ValueError('原料对齐状态应答无效：'+alignment)
                    with self.lock: self.state['raw_alignment']=alignment
                    self.event('原料对齐状态：'+alignment)
                    sequence_start=2
                    if version=='RAW GRAB V6':
                        sequence_start=self.read_raw_v6_pose(port,sequence_start)
                    if action=='raw_unlock':
                        if version=='RAW GRAB V6':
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
                    if version not in ('RAW GRAB V4','RAW GRAB V5','RAW GRAB V6'):raise ValueError('读取夹爪PWM需要RAW GRAB V4以上固件')
                    readings=[request(port,seq,'H',selector) for seq,selector in enumerate(range(3),sequence_start)]
                    if not re.fullmatch(r'P\d{4}E[01]M[0-3]A\d{1,2}',readings[0]) or not re.fullmatch(r'S\d{4}N\d{5}',readings[1]) or readings[2] not in ('TICK0','TICK1'):
                        raise ValueError('夹爪PWM诊断应答无效：'+str(readings))
                    with self.lock:self.state['claw_pwm']=readings
                    self.event('夹爪PWM寄存器：'+' / '.join(readings)+'；寄存器不能证明引脚波形或舵机到位');return
                if action=='query': self.event('主控版本：'+version);return
                with self.lock: pose=copy.deepcopy(self.state);settings=dict(self.settings)
                if version=='RAW GRAB V6' and not pose['pose_ready'] and action not in ('prepare','open'):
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
                if action in ('lift_to','grasp','upper') and version not in ('CAL PUSH V4','RAW GRAB V1','RAW GRAB V2','RAW GRAB V3','RAW GRAB V4','RAW GRAB V5','RAW GRAB V6'):
                    raise ValueError('当前固件不支持独立升降')
                commands=[]
                if action=='push_step': commands=[('F',value)]
                elif action=='push_to':
                    if pose['push_mm'] is None: raise ValueError('前推软件坐标未知，先确认准备位')
                    if not settings['ready_push_mm']-settings['push_limit_mm']<=value<=settings['ready_push_mm']+settings['push_limit_mm']:
                        raise ValueError('前推目标超出网页软范围；STM32也有独立限位')
                    current=pose['push_mm']
                    while current!=value:
                        step=max(-5,min(5,value-current));commands.append(('F',step));current+=step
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
                    current=pose['yaw_deg']
                    while current!=value:
                        current+=max(-5,min(5,value-current));commands.append(('R',current))
                elif action=='prepare':
                    if version.startswith('CAL PUSH'):
                        commands=[('P',0)]
                    elif version in ('RAW GRAB V5','RAW GRAB V6'):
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
                for seq,(op,number) in enumerate(commands,sequence_start):
                    if self.cancel.is_set(): self.event('已取消后续步骤，保持最后应答位置');break
                    if seq>99: raise ValueError('动作序列过长')
                    self.event('发送 %s %+d'%(op,number))
                    try:
                        result=request(port,seq,op,number)
                    except TimeoutError:
                        with self.lock:
                            self.state['uncertain']=True
                            if version=='RAW GRAB V6': self.state['pose_ready']=False
                            if op=='F': self.state['push_mm']=None
                            if op=='D': self.state['lift_mm']=None
                            if op in ('R','P'): self.state['yaw_deg']=None
                            if op=='P': self.state.update(push_mm=None,lift_mm=None)
                            if op in ('O','C'): self.state['claw']='未知'
                        raise
                    self.event('%s %+d → %s'%(op,number,result))
                    if result!='DONE': raise ValueError('主控拒绝动作：'+result)
                    with self.lock:
                        if version!='RAW GRAB V6':
                            if op=='F' and self.state['push_mm'] is not None: self.state['push_mm']+=number
                            if op=='D': self.state['lift_mm']=number
                            if op=='R': self.state['yaw_deg']=number
                            if op=='P': self.state.update(push_mm=40,lift_mm=0,yaw_deg=180,claw='开爪')
                        if op=='O': self.state['claw']='开爪'
                        if op=='C': self.state['claw']='闭爪'
                else:
                    if version=='RAW GRAB V6':
                        self.read_raw_v6_pose(port,sequence_start+len(commands))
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
                page=Path(__file__).with_name('calibration_web.html').read_text(encoding='utf-8').replace('__TOKEN__',panel.token)
                self.send(200,page,'text/html; charset=utf-8')
            elif path=='/api/state': self.send(200,json.dumps(panel.snapshot(),ensure_ascii=False))
            elif path=='/calibration_ui.js':
                self.send(200,Path(__file__).with_name('calibration_ui.js').read_text(encoding='utf-8'),'text/javascript; charset=utf-8')
            elif path=='/navigation_ui.js':
                self.send(200,Path(__file__).with_name('navigation_ui.js').read_text(encoding='utf-8'),'text/javascript; charset=utf-8')
            elif path=='/snapshot.jpg':
                with panel.lock: frozen=panel.frozen
                self.send(200,frozen,'image/jpeg') if frozen else self.send(404,'{}')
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
            elif path=='/api/navigation':
                if not panel.motion_lock.acquire(False): raise ValueError('动作期间不能修改导航配置')
                try: panel.navigation.save(data)
                finally: panel.motion_lock.release()
                panel.event('导航配置已保存；导出头文件并重新烧录后生效')
            elif path=='/api/settings': panel.save_settings(data)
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
