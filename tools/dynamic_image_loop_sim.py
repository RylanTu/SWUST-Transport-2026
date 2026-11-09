"""无设备图像闭环仿真：渲染 → 原识别/服务 → 原协议 → 简化机构。

不打开相机、串口或网络。服务算法不替换；仅替换时间和采集设备。
按用户约定，回转指令立即成为实际角度。前推/升降为有限速度执行器。
几何接近不代表物理抓牢；不模拟接触力和完整机构碰撞。
"""
import argparse
import contextlib
import hashlib
import io
import json
import math
import struct
import sys
import inspect
from collections import deque
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vision'))
import dynamic_pick_service as online
from dynamic_grasp import pixel_to_base
from scene_rasterizer import Rasterizer
from ring_contact_scene import first_contact, Attachment
from ring_grasp_geometry import PROFILE, BAND_HEIGHT, half_ring_faces, closed_contact

OUT = ROOT / 'output/dynamic-image-loop-20261106'


def simulation_config():
    """仅内存测试夹具；验证标志只为运行仿真服务，绝不导出为实车标定。"""
    limits = json.loads((ROOT/'vision/dynamic_pick_calibration.example.json').read_text(encoding='utf8'))['limits']
    lens=json.loads((ROOT/'output/two-camera-calibration-20261029/motion_lenses.json').read_text(encoding='utf8'))['profiles']['gripper']['lens']
    return dict(schema=1, mount_revision='guide-forward-25-v1',
        hand_eye_validated=True, timing_validated=True, swept_volume_validated=True,
        capture_validated=True, image_size=[1280, 960],
        camera_matrix=lens['matrix'], distortion=lens['distortion'],
        tool_from_camera=[[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 160], [0, 0, 0, 1]],
        base_radius_mm=170, home_grip_z_mm=180, yaw_zero_deg=283.5, yaw_sign=1,
        validated_joint_box=[[25, 190], [0, 135], [233.5, 333.5]],
        camera_latency_seconds=.04, feedback_latency_seconds=0,
        command_latency_seconds=.02, encoder_latency_seconds=0,
        materials={str(i): dict(top_z_mm=150, grasp_z_mm=120, top_radius_mm=15) for i in (1,2,6)},
        limits=limits)


class Scene:
    """三维圆盘与圆台网格，经随动针孔相机投影；真值不传给检测器。

    盘径300、轨道半径100、物料底径50/顶径30/高60来自规则及CAD。
    盘心到基座350、盘高90、相机安装160和内参是待实测假设。
    """
    def __init__(self, config, period, direction=1, pause=False, dwell_seconds=1.):
        self.geometry = online.Geometry(config)
        self.period, self.direction, self.pause = period, direction, pause
        self.center_x=config.get('simulation_disk_center_x_mm',350)
        self.theta = math.pi
        self.index_phase = 'dwell'
        if not math.isfinite(dwell_seconds) or dwell_seconds<=0:raise ValueError('DWELL')
        self.dwell_seconds=dwell_seconds
        self.index_remaining = dwell_seconds
        self.rng = np.random.default_rng(17)
        self.rasterizer=Rasterizer(self.geometry.k,self.geometry.distortion)

    def advance(self, dt, t):
        if self.pause == 'indexed':
            # 从上方看顺时针为负角度。每移动120°停dwell_seconds秒，按事件切分dt，
            # 不用浮点角度相等判断停点。period表示纯转动一圈时间，不含停顿。
            remaining=dt
            while remaining>1e-10:
                span=min(remaining,self.index_remaining)
                if self.index_phase=='move':
                    self.theta+=self.direction*2*math.pi/self.period*span
                remaining-=span;self.index_remaining-=span
                if self.index_remaining<=1e-10:
                    self.index_phase='move' if self.index_phase=='dwell' else 'dwell'
                    self.index_remaining=self.period/3 if self.index_phase=='move' else self.dwell_seconds
            return
        if self.period and not (self.pause and .4 <= t % 6 < 1.2):
            self.theta += self.direction*2*math.pi/self.period*dt

    def objects(self):
        objects=[np.array([self.center_x+100*math.cos(self.theta+i*2*math.pi/3),
                          100*math.sin(self.theta+i*2*math.pi/3), 90.]) for i in range(3)]
        if getattr(self,'attached_center',None) is not None:
            objects[self.attached_index]=self.attached_center.copy()
        return objects

    @staticmethod
    def ring(center, radius, z, count=64):
        a = np.linspace(0, 2*math.pi, count, endpoint=False)
        return np.column_stack((center[0]+radius*np.cos(a), center[1]+radius*np.sin(a), np.full(count,z)))

    def render(self, pose, ring_fraction=None):
        frame = np.full((960,1280,3), 164, np.uint8)
        inverse = np.linalg.inv(self.geometry.camera(pose))
        faces = []

        def face(vertices, color):
            cam = (inverse @ np.column_stack((vertices, np.ones(len(vertices)))).T).T[:,:3]
            if np.any(cam[:,2] <= 1):
                return
            faces.append((cam,color))

        face(self.ring([self.center_x,0],150,90), (218,220,221))
        face(self.ring([self.center_x,0],50,90.2), (185,190,191))
        # 简化光照：可见圆台侧面比顶面暗，不用理想彩色点代替物块。
        for center, color in zip(self.objects(), ((35,35,205),(35,215,220),(210,130,35))):
            levels=[self.ring(center,r,center[2]+z) for z,r in PROFILE]
            for bottom,top in zip(levels,levels[1:]):
                for i in range(64):
                    j=(i+1)%64
                    shade=.62+.12*math.cos(i/64*2*math.pi)
                    face(np.array([bottom[i],bottom[j],top[j],top[i]]),tuple(int(c*shade) for c in color))
            face(levels[-1],color)
        if ring_fraction is not None:
            tool=self.geometry.tool(pose)
            for polygon in half_ring_faces(ring_fraction):
                world=(tool@np.c_[polygon,np.ones(len(polygon))].T).T[:,:3]
                face(world,(235,235,235))
        frame=self.rasterizer.render(faces)
        frame = cv2.GaussianBlur(frame,(3,3),.6)
        return frame


class MemoryCamera:
    def __init__(self):
        self.frames=deque(maxlen=16)
    def snapshot(self,before=None):
        return next((r for r in reversed(self.frames) if before is None or r[0]<=before),None)
    def close(self):
        pass


class MemoryPort:
    def __init__(self):
        self.sent=[]
    def write(self,data):
        # 同样校验线上二进制报文，不绕过量化精度。
        assert len(data)==19 and data[:2]==b'\xffD' and data[-1]==254
        checksum=0
        for byte in data[1:-1]:
            checksum ^= byte
        assert checksum==0
        self.sent.append(struct.unpack('<HHBhhhHH',data[2:17]))


def run_case(name,period,direction=1,pause=False,color=1,tilt=0,seconds=21,start_push=40,start_lift=0,lane=False,scan=False,arc=False,processing_seconds=0,scheduler_aware=False,initial_angle_deg=180,dwell_seconds=1.,ring_model=False,ring_center_above_base=59.05025253169415,closure_event=None,post_close_follow_seconds=0,contact_mode=False,indexed=False,indexed_start_moving=False):
    config=simulation_config()
    if indexed:
        config['base_radius_mm']=115.74828255
        config['simulation_disk_center_x_mm']=222.6227512
        config['validated_joint_box'][0]=[1,190]
        config['contour_first']=True
        config['indexed_search']=dict(validated=True,centers_xy_mm=[
            [122.6227512,0],[272.6227512,86.6025404],[272.6227512,-86.6025404]],
            safe_lift_mm=0,search_radius_mm=20)
    if ring_model:
        # 用户确认环带下沿对齐顶部直段下沿；工具原点仍为仿真定义，不写回实车标定。
        for material in config["materials"].values():
            material["grasp_z_mm"]=90+ring_center_above_base
    if contact_mode and closure_event=='start':
        # 独立压力测试：初始盘静止，闭合20ms后才突启。取消的是仿真假具
        # 的停顿剩余时间预判，以确保确实触发事件；不写回生产配置。
        if config.get('rolling_follow'):config['rolling_follow'].pop('minimum_dwell_seconds',None)
    grasp_z=config["materials"][str(color)]["grasp_z_mm"]
    if scheduler_aware:
        # 由模拟器的20ms执行网格推导，不按抓取结果调参。24ms处理+20ms传输
        # 会在60ms执行，因此处理完成到执行为36ms，并非仅20ms传输时间。
        config['command_latency_seconds']=math.ceil((processing_seconds+.02)/.02-1e-9)*.02-processing_seconds
    if lane:
        wait=online.Geometry(config).inverse([270,-60],160,283.5)
        config['capture_lane']=dict(validated=True,wait_pose=wait.tolist(),safe_lift_mm=0,
            capture_xy_box=[[240,310],[-70,70]],loss_seconds=.16)
        config['closure_geometry']=dict(validated=True,material_radius_mm=20,
            open_radius_mm=32,center_tolerance_mm=2)
        if scan:
            g=online.Geometry(config)
            config['capture_lane']['scan_poses']=[g.inverse(p,180,283.5).tolist() for p in ([270,-60],[250,0],[270,60])]
            config['capture_lane']['scan_dwell_seconds']=.12
        if arc:
            config['capture_lane']['search_arc']=dict(center_xy_mm=[350,0],radius_mm=100,
                start_deg=225,end_deg=135,speed_deg_s=60)
            config['continuous_follow']=True
    if tilt:
        a=math.radians(tilt)
        ry=np.array([[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]])
        tc=np.array(config['tool_from_camera'],float);tc[:3,:3]=ry@tc[:3,:3]
        config['tool_from_camera']=tc.tolist()
    scene=Scene(config,period,direction,pause,dwell_seconds)
    if indexed_start_moving:
        if pause!='indexed': raise ValueError('INDEXED START MODE')
        scene.index_phase='move';scene.index_remaining=period/3
    scene.theta=math.radians(initial_angle_deg)
    port,reader=MemoryPort(),MemoryCamera()
    service=online.DynamicPickService(None,port,config)
    if post_close_follow_seconds:
        if not 0<post_close_follow_seconds<=2:raise ValueError('SIM POST CLOSE BUDGET')
        # 仅离线替换动作窗口所有者，不改变真实MCU在闭爪完成时的退出逻辑。
        service.closing_follow=service._closing_follow_update
    target_index={1:0,2:1,6:2}[color]
    pose=np.array([float(start_push),float(start_lift),283.5]); goal=pose.copy()
    image_queue=deque(); command_queue=deque(); records=[]; pictures=[]
    now=[100.]; close_at=None; result='simulation_budget'; dt=.02
    close_started=None;closure_interference=False;closure_peak_error=0.
    closing_updates=0
    closing_detection_calls=0
    ring_contacts=[]
    picture_times=[]
    first_close_error=None;visual_confirmed_frames=0;confirmed_stamp=None;post_close_visual_error=None
    receive_step_rejection=None
    attachment=None;contact_event=None;contact_fraction=0.;lift_origin=None;lift_detection_calls=0;lift_missing=0
    previous_fraction=0.
    indexed_complete=False;recoveries=0
    log=io.StringIO(); detect_times=[]
    hold_reasons={};last_candidates=[0]
    original_hold=service.hold
    def traced_hold(*args):
        line=inspect.currentframe().f_back.f_lineno
        hold_reasons[str(line)]=hold_reasons.get(str(line),0)+1
        return original_hold(*args)
    service.hold=traced_hold
    original_detect=online.detect

    def measured_detect(*args,**kwargs):
        import time
        start=time.perf_counter()
        points=original_detect(*args,**kwargs)
        last_candidates[0]=len(points)
        detect_times.append((time.perf_counter()-start)*1000)
        # 显式模拟处理耗时；结果用完成时刻预测，执行目标另排到该时刻之后。
        now[0] += processing_seconds
        return points

    with patch.object(online,'LatestFrame',lambda *args:reader), \
         patch.object(online,'detect',measured_detect), \
         patch.object(online.time,'monotonic',lambda:now[0]), \
         contextlib.redirect_stdout(log):
        # material()也为内存哑设备；不触发OpenCV VideoCapture。
        service.cameras=type('Cameras',(),{'material':lambda self:None})()
        for step in range(int(seconds/dt)+1):
            t=step*dt; now[0]=100+t
            old_pose=pose.copy();old_objects=scene.objects()
            if attachment is not None and (not indexed or indexed_complete):
                goal=pose.copy();goal[1]=max(0.,lift_origin[1]-15.)
            while command_queue and command_queue[0][0]<=t+1e-9:
                _,packet=command_queue.popleft()
                action=packet[2]
                if action in (1,2):
                    target=np.array(packet[3:6],float)/10
                    if close_at is not None and action==1:
                        closing_updates+=1
                        if np.any(np.abs(target-pose)>np.array([8.,1.5,3.])+1e-9):
                            # 按接收时姿态检验，延迟旧反馈下合法的指令仍可能被MCU拒绝。
                            receive_step_rejection=dict(t=t,pose=pose.tolist(),target=target.tolist(),delta=(target-pose).tolist())
                            break
                    if not ((1 if indexed else 25)<=target[0]<=190 and 0<=target[1]<=135 and 233.5<=target[2]<=333.5):
                        raise AssertionError('模拟MCU收到越界目标')
                    goal=target
                    if action==2 and close_at is None:
                        close_started=t
                        close_at=t+packet[7]/1000
                        service.handle(f'#A,1,{packet[1]},ACCEPTED')
                elif action==5 and indexed:
                    recoveries+=1
                    close_started=close_at=None;previous_fraction=0.
                    if attachment is not None:
                        result='recovery_after_contact_unverified';receive_step_rejection={'reason':result};break
                    goal=pose.copy();goal[1]=packet[4]/10
                elif action==4 and indexed:
                    indexed_complete=True
                    command_queue.clear()  # MCU接收完成包立即退出，不再执行旧跟随包。
                    if attachment is not None:
                        goal=pose.copy();goal[1]=max(0.,lift_origin[1]-15.)
                    break
                elif action in (0,3):
                    goal=pose.copy()
            if receive_step_rejection is not None:
                result=receive_step_rejection.get('reason','mcu_receive_step_rejected');break
            # 实际角跟随PWM指令角，但PWM指令本身受400°/s限制，不能瞬移。
            pose[:2]+=np.clip(goal[:2]-pose[:2],[-250*dt,-100*dt],[250*dt,100*dt])
            pose[2]+=np.clip(goal[2]-pose[2],-400*dt,400*dt)
            # 用闭合开始后的事件注入测试延迟盲区；真值不送给识别服务。
            if close_started is not None and t-close_started>=.02-1e-9 and closure_event:
                if closure_event=='start':scene.theta+=direction*2*math.pi/period*dt
                elif closure_event!='stop':raise ValueError('CLOSURE EVENT')
            elif not (contact_mode and closure_event=='start'):
                scene.advance(dt,t)
            if contact_mode and attachment is None:
                proposed_fraction=0. if close_started is None else min(1.,(t-close_started)/max(close_at-close_started,1e-6))
                objects=scene.objects()
                collision=first_contact(scene.geometry,old_pose,pose,previous_fraction,proposed_fraction,old_objects,objects)
                if collision is not None:
                    alpha,index=collision
                    pose=old_pose+(pose-old_pose)*alpha
                    contact_fraction=previous_fraction+(proposed_fraction-previous_fraction)*alpha
                    center=old_objects[index]+(objects[index]-old_objects[index])*alpha
                    contact_event=dict(time=t-dt+alpha*dt,index=index,pose=pose.tolist(),center=center.tolist(),fraction=contact_fraction,
                                       phase='closing' if close_started is not None else 'approach')
                    if index!=target_index or close_started is None:
                        result='wrong_object_contact' if index!=target_index else 'approach_contact_blocked'
                        pictures.append(Image.fromarray(cv2.cvtColor(cv2.resize(scene.render(pose,contact_fraction),(640,480)),cv2.COLOR_BGR2RGB)));picture_times.append(t)
                        break
                    attachment=Attachment(scene.geometry.tool(pose),center)
                    scene.attached_index=index;scene.attached_center=center.copy()
                    lift_origin=pose.copy();command_queue.clear();goal=pose.copy()
                previous_fraction=proposed_fraction
            if attachment is not None:
                scene.attached_center=attachment.center(scene.geometry.tool(pose))
            if close_started is not None:
                fraction=contact_fraction if attachment is not None else min(1,(t-close_started)/max(close_at-close_started,1e-6))
                aperture=32-12*fraction
                actual_tool=scene.geometry.tool(pose)[:3,3]
                close_error=float(np.linalg.norm(actual_tool[:2]-scene.objects()[target_index][:2]))
                closure_peak_error=max(closure_peak_error,close_error)
                # 几何干涉代理：偏心物块超出渐缩夹口。不能据此计算真实推力或抓牢。
                closure_interference |= close_error > aperture-20+2
                if ring_model:
                    ring_contacts.append(closed_contact(actual_tool[:2]-scene.objects()[target_index][:2],actual_tool[2]-scene.objects()[target_index][2]))
            if step%2==0:
                frame=scene.render(pose, (fraction if close_started is not None else 0.) if ring_model else None)
                if close_started is not None and not ring_model:
                    # 相机上可见的两侧夹指；外形/夹口均是假设，只作遮挡敏感性示意。
                    tool_matrix=scene.geometry.tool(pose)
                    for sign in (-1,1):
                        finger=np.array([[sign*aperture,-28,0],[sign*(aperture+8),-28,0],
                                         [sign*(aperture+8),28,0],[sign*aperture,28,0]])
                        world=(tool_matrix@np.c_[finger,np.ones(4)].T).T[:,:3]
                        cam=(np.linalg.inv(scene.geometry.camera(pose))@np.c_[world,np.ones(4)].T).T[:,:3]
                        uv,_=cv2.projectPoints(cam,np.zeros(3),np.zeros(3),scene.geometry.k,scene.geometry.distortion)
                        cv2.fillPoly(frame,[np.round(uv.reshape(-1,2)).astype(np.int32)],(235,235,235))
                image_queue.append((t+.04,100+t,frame))
                while image_queue and image_queue[0][0]<=t+1e-9:
                    _,stamp,ready=image_queue.popleft();reader.frames.append((stamp,ready))
                if attachment is not None:
                    # 离盘阶段继续识别：顶面高度由已知相对几何与机构高度推导。
                    # 不再追转盘上的原目标位置，不重新创建场景或重新居中物块。
                    material=dict(service.material)
                    material['top_z_mm']=scene.attached_center[2]+60
                    points=online.detect(frame,scene.geometry,pose,material)
                    lift_detection_calls+=1
                    if not points:lift_missing+=1
                before=len(port.sent)
                before_detect=len(detect_times)
                # V3非阻塞闭合保持遥测，旧模式闭合期间不虚构遥测。
                if not indexed_complete and (attachment is None or indexed) and (close_at is None or arc or indexed):
                    version=5 if indexed else (3 if arc else 2)
                    service.handle(f'#D,1,{step//2+1},{color},{round(t*1000)},{pose[0]:.5f},{pose[1]:.5f},{pose[2]:.5f},0,0,{version}')
                if close_started is not None:
                    closing_detection_calls+=len(detect_times)-before_detect
                for packet in port.sent[before:]:
                    command_queue.append((now[0]-100+.02,packet))
                tool=scene.geometry.tool(pose)[:3,3]
                error=float(np.linalg.norm(tool[:2]-scene.objects()[target_index][:2]))
                records.append(dict(scene_theta=scene.theta,objects=[p.tolist() for p in scene.objects()],
                    attached=attachment is not None,ring_fraction=fraction if close_started is not None else 0.,t=t,pose=pose.tolist(),goal=goal.tolist(),error_mm=error,
                    action=port.sent[-1][2] if port.sent else None,
                    candidates=last_candidates[0],
                    decision=getattr(service,'last_decision',None),
                    lane_phase=service.lane.phase if getattr(service,'lane',None) else None,
                    tracked=service.tracker.count if hasattr(service,'tracker') else 0))
                if step%10==0 or close_started is not None:
                    preview=cv2.resize(frame,(640,480))
                    cv2.putText(preview,f'{name}  t={t:.2f}s  error={error:.1f}mm',(15,25),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),2)
                    cv2.putText(preview,f'push={pose[0]:.1f} lift={pose[1]:.1f} yaw={pose[2]:.1f}',(15,455),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
                    pictures.append(Image.fromarray(cv2.cvtColor(preview,cv2.COLOR_BGR2RGB)));picture_times.append(t)
            if attachment is not None:
                if scene.attached_center[2]>=contact_event['center'][2]+14.9:
                    result='contact_rule_lifted';break
                continue
            if service.session is None and step>2:
                result='service_abort';break
            if indexed and not indexed_complete: continue
            if close_at is not None and t+1e-9>=close_at:
                tool=scene.geometry.tool(pose)[:3,3]
                error=float(np.linalg.norm(tool[:2]-scene.objects()[target_index][:2]))
                if first_close_error is None:first_close_error=error
                if post_close_follow_seconds:
                    # 验收使用新曝光下的观测与同刻机构姿态，不用仿真真值驱动完成。
                    stamp=service.tracker.stamp
                    if stamp is not None and stamp!=confirmed_stamp and stamp>=100+close_at:
                        confirmed_stamp=stamp
                        exposure=service.history.at(stamp)
                        q=[exposure[k] for k in ('push_mm','lift_mm','yaw_deg')]
                        post_close_visual_error=float(np.linalg.norm(scene.geometry.tool(q)[:2,3]-service.tracker.point))
                        visual_confirmed_frames=(visual_confirmed_frames+1 if post_close_visual_error<=config['limits']['capture_error'] else 0)
                    if visual_confirmed_frames>=2:
                        result='visual_reacquired_contact_unverified';break
                    if t>=close_at+post_close_follow_seconds:
                        result='post_close_follow_timeout';break
                    continue
                result='geometric_capture' if error<=config['limits']['capture_error'] and abs(tool[2]-grasp_z)<=config['limits']['height_tolerance'] and not closure_interference else 'geometric_miss'
                if ring_model:
                    result='tracking_aligned_contact_unverified' if error<=config['limits']['capture_error'] and abs(tool[2]-grasp_z)<=config['limits']['height_tolerance'] else 'tracking_miss_contact_unverified'
                break
    directory=OUT/name;directory.mkdir(parents=True,exist_ok=True)
    durations=[max(20,int(round((b-a)*1000))) for a,b in zip(picture_times,picture_times[1:])]+[40]
    pictures[0].save(directory/'replay.gif',save_all=True,append_images=pictures[1:],duration=durations,loop=0)
    pictures[min(5,len(pictures)-1)].save(directory/'camera.png')
    pictures[-1].save(directory/'final.png')
    (directory/'service.log').write_text(log.getvalue(),encoding='utf8')
    (directory/'trace.json').write_text(json.dumps(records,indent=2),encoding='utf8')
    final_tool=scene.geometry.tool(pose)[:3,3]
    summary=dict(indexed=indexed,recoveries=recoveries,indexed_complete=indexed_complete,case=name,result=result,end_seconds=t,close_at=close_at,
        contact_mode=contact_mode,contact_event=contact_event,lift_detection_calls=lift_detection_calls,lift_missing_frames=lift_missing,
        lifted_mm=float(scene.attached_center[2]-contact_event["center"][2]) if attachment is not None else 0.,
        receive_step_rejection=receive_step_rejection,post_close_follow_seconds=post_close_follow_seconds,first_close_error_mm=first_close_error,post_close_visual_error_mm=post_close_visual_error,
        closure_event=closure_event,ring_model=ring_model,ring_center_above_base_mm=ring_center_above_base if ring_model else None,
        ring_contact_samples=ring_contacts,closing_detection_calls=closing_detection_calls,
        closure_proxy_applicable=not ring_model,
        initial_angle_deg=initial_angle_deg,
        dwell_seconds=dwell_seconds,
        disk_mode=pause,motion_period_seconds=period,direction=direction,
        start_push_mm=start_push,
        start_lift_mm=start_lift,
        lane_enabled=lane,closure_interference=None if ring_model else closure_interference,closure_peak_error_mm=closure_peak_error,
        active_scan=scan,
        continuous_arc=arc,closing_follow_updates=closing_updates,
        processing_seconds=processing_seconds,yaw_speed_limit_deg_s=400,
        scheduler_aware=scheduler_aware,configured_command_latency=config['command_latency_seconds'],
        color=color,camera_tilt_deg=tilt,hold_caller_lines=hold_reasons,
        minimum_error_mm=min(r['error_mm'] for r in records),
        final_error_mm=float(np.linalg.norm(final_tool[:2]-scene.objects()[target_index][:2])),
        final_height_error_mm=abs(float(final_tool[2])-grasp_z),
        detection_calls=len(detect_times),detection_median_ms=float(np.median(detect_times)) if detect_times else None,
        action_counts={str(a):sum(p[2]==a for p in port.sent) for a in range(6)})
    print(json.dumps(summary),flush=True)
    return summary


def self_check():
    geometry=online.Geometry(simulation_config())
    for pose in ([40,0,283.5],[80,40,263.5],[100,60,303.5]):
        point=np.array([260.,15.,150.]);uv=geometry.project(point,pose)
        np.testing.assert_allclose(pixel_to_base(uv,geometry.k,geometry.camera(pose),150),point,atol=1e-8)
    scene=Scene(simulation_config(),0)
    pose=[80,0,283.5]
    points=online.detect(scene.render(pose),geometry,pose,dict(simulation_config()['materials']['1'],color='1'))
    # 只验证真实检测器有返回；定位偏差是实验结果，不能假设合成图一定准确。
    assert points and all(np.isfinite(p).all() for p in points)
    print('Rendered static detection error mm:',min(np.linalg.norm(p-scene.objects()[0][:2]) for p in points),flush=True)


def main():
    global OUT
    parser=argparse.ArgumentParser();parser.add_argument('--case',default='all');parser.add_argument('--indexed',action='store_true');parser.add_argument('--lane',action='store_true');parser.add_argument('--scan',action='store_true');parser.add_argument('--arc',action='store_true');args=parser.parse_args()
    if args.indexed:
        OUT=ROOT/'output/dynamic-indexed-loop-20261106'
    if args.lane:
        OUT=ROOT/'output/dynamic-capture-lane-20261106'
    if args.scan:
        args.lane=True
        OUT=ROOT/'output/dynamic-active-scan-20261106'
    if args.arc:
        args.lane=True;args.scan=True
        OUT=ROOT/'output/dynamic-continuous-arc-20261106'
    OUT.mkdir(parents=True,exist_ok=True);self_check()
    cases=[('stationary',0),('moving_10s',10),('moving_6s',6),('reverse_10s',10,-1),('pause_8s',8,1,True),
           ('yellow_10s',10,1,False,2),('cyan_10s',10,1,False,6),('tilted_10s',10,1,False,1,7)]
    if args.indexed:
        cases=[(f'cw_{period}s_color{color}',period,-1,'indexed',color) for period in (6,10) for color in (1,2,6)]
    summaries=[run_case(*case,lane=args.lane,scan=args.scan,arc=args.arc) for case in cases if args.case in ('all',case[0])]
    provenance={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in
        [ROOT/'vision/dynamic_pick_service.py',ROOT/'vision/dynamic_grasp.py',ROOT/'vision/material_circle_fast.py',ROOT/'firmware/app/dynamic_pick_runtime.h']}
    (OUT/'results.json').write_text(json.dumps(dict(cases=summaries,source_sha256=provenance,
        assumptions={'yaw':'command equals actual; user requested','camera':'synthetic 1280x960; saved gripper lens intrinsics/distortion; extrinsics assumed',
        'hardware':'no hardware, network, UART; MCU simplified protocol executor, not C firmware execution',
        'scope':'one requested color; optional circular search and closure tracking; no tray/contact dynamics',
        'time':'40ms image latency + 20ms command latency; PC detection wall time reported separately, not added'}),indent=2),encoding='utf8')


if __name__=='__main__':
    main()
