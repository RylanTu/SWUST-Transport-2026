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
from collections import deque
from pathlib import Path
import cv2
import numpy as np
from dynamic_parallel_descent import descent_clear
from dynamic_close_tracking import associate_closing_target
from arm_pose_history import ArmPoseHistory
from dynamic_grasp import Limits, Tracker, CircularTracker, pixel_to_base
from dynamic_capture_lane import CaptureLane, closure_path_clear, rolling_closure_path_clear


def packet(session, sequence, action, pose=(0, 0, 0), age_ms=0, close_ms=0):
    """与C端15字节载荷一致，位置0.1mm、角度0.1°；超界拒绝，不能截断溢出。"""
    values = [int(round(float(v)*10)) for v in pose]
    body = struct.pack('<HHBhhhHH', session, sequence, action, *values,
                       max(0, int(math.ceil(age_ms))), int(round(close_ms)))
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
        if self.k.shape != (3, 3) or self.tc.shape != (4, 4):
            raise ValueError('DYNAMIC MATRIX')
        if not all(np.isfinite(v).all() for v in (self.k, self.distortion, self.tc)):
            raise ValueError('DYNAMIC FINITE')
        r = self.tc[:3, :3]
        if not np.allclose(r.T.dot(r), np.eye(3), atol=1e-5) or np.linalg.det(r) < .999:
            raise ValueError('DYNAMIC ROTATION')
        if not np.allclose(self.tc[3], [0, 0, 0, 1]) or self.k[0, 0] <= 0 or self.k[1, 1] <= 0:
            raise ValueError('DYNAMIC MATRIX')
        if config['yaw_sign'] not in (-1, 1):
            raise ValueError('DYNAMIC YAW SIGN')

    def tool(self, pose):
        push, lift, yaw = pose
        angle = math.radians((yaw-self.c['yaw_zero_deg'])*self.c['yaw_sign'])
        co, si = math.cos(angle), math.sin(angle)
        radius = self.c['base_radius_mm'] + push
        return np.array([[co, -si, 0, radius*co], [si, co, 0, radius*si],
                         [0, 0, 1, self.c['home_grip_z_mm']-lift], [0, 0, 0, 1.]])

    def undistort(self, frame):
        """镜头内参不随机构移动；缓存映射，避免每帧重新生成全图映射。"""
        size = (frame.shape[1], frame.shape[0])
        if self._undistort_size != size:
            self._undistort_maps = cv2.initUndistortRectifyMap(
                self.k, self.distortion, None, self.k, size, cv2.CV_16SC2)
            self._undistort_size = size
        return cv2.remap(frame, *self._undistort_maps, interpolation=cv2.INTER_LINEAR)

    def camera(self, pose):
        return self.tool(pose).dot(self.tc)

    def inverse(self, xy, z, near_yaw):
        angle = math.degrees(math.atan2(xy[1], xy[0])) / self.c['yaw_sign'] + self.c['yaw_zero_deg']
        angle += round((near_yaw-angle)/360)*360
        return np.array([np.linalg.norm(xy)-self.c['base_radius_mm'],
                         self.c['home_grip_z_mm']-z, angle])

    def project(self, point, pose):
        p = np.linalg.inv(self.camera(pose)).dot(np.r_[point, 1])[:3]
        if p[2] <= 0:
            raise ValueError('TARGET BEHIND CAMERA')
        uv = self.k.dot(p)
        return uv[:2]/uv[2]

    def corridor(self, start, end):
        # 这是实测无碰撞关节盒，不把“末端可达”误当作整条扫掠路径安全。
        # 凸盒内插值始终在盒内；整个盒需覆盖夹爪、相机及物块外形进行机械验证。
        bounds = np.asarray(self.c['validated_joint_box'], float)
        return bounds.shape == (3, 2) and all(
            np.isfinite(q).all() and np.all(q >= bounds[:, 0]) and np.all(q <= bounds[:, 1])
            for q in (np.asarray(start), np.asarray(end)))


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
            stamp = time.monotonic()-self.lag
            if not ok or frame is None:
                self.stopped.wait(.01)
                continue
            with self.lock:
                self.value = (stamp, frame)
                self.frames.append(self.value)

    def snapshot(self, before=None):
        with self.lock:
            if before is None:
                return self.value
            # 最新图可能晚于最新反馈；选最近一张已有姿态包围的图，不外推姿态。
            return next((row for row in reversed(self.frames) if row[0] <= before), None)

    def close(self):
        self.stopped.set()
        self.thread.join(timeout=1)
        # 读帧线程卡在驱动中时，调用方不能把同一个相机交给另一个识别线程。
        if self.thread.is_alive():
            raise RuntimeError('DYNAMIC CAMERA READ BLOCKED')


def detect(frame, geometry, pose, material, predicted=None, prepared=None):
    """按实际投影尺寸归一化至36px再调用现有圆检测；恢复全幅坐标后再投影。
    大尺寸近景不会被旧算法的65px半径上限丢掉。完整圆验证失败则保持，不猜中心。
    """
    from recognition import material_top_circles, color_mask
    from material_circle_fast import target_circles, contour_first_top
    height, width = frame.shape[:2]
    if [width, height] != geometry.c['image_size']:
        raise ValueError('DYNAMIC IMAGE SIZE')
    matrix = geometry.camera(pose)
    if geometry.c.get('plane_rectified',False):
        # 顶面是已知高度的平面：先消除透视再检测圆，避免将斜视椭圆硬当圆。
        # 该路径需要可靠手眼/高度，保留显式配置，不默认套用到实车。
        corners=np.array([[0,0],[width-1,0],[width-1,height-1],[0,height-1]],np.float32)
        world=np.array([pixel_to_base(p,geometry.k,matrix,material['top_z_mm'])[:2] for p in corners])
        lo=world.min(axis=0);hi=world.max(axis=0)
        if predicted is not None:
            lo=np.maximum(lo,np.asarray(predicted)-60);hi=np.minimum(hi,np.asarray(predicted)+60)
        scale=36/material['top_radius_mm']
        size=np.ceil((hi-lo)*scale).astype(int)
        if np.any(size<=0) or np.any(size>2048):return []
        transform=cv2.getPerspectiveTransform(corners,((world-lo)*scale).astype(np.float32))
        flat=cv2.warpPerspective((geometry.undistort(frame) if prepared is None else prepared),transform,tuple(size),borderValue=(180,180,180))
        detector=contour_first_top if geometry.c.get('contour_first',False) else material_top_circles
        previous=None if predicted is None else (np.asarray(predicted)-lo)*scale
        rows=target_circles(flat,material['color'],detector,color_mask,36,previous=previous)
        if not rows and previous is not None:
            rows=target_circles(flat,material['color'],detector,color_mask,36)
        return [np.array([r['u'],r['v']])/scale+lo for r in rows]
    center = predicted if predicted is not None else pixel_to_base(
        (width/2, height/2), geometry.k, matrix, material['top_z_mm'])[:2]
    center3 = np.r_[center, material['top_z_mm']]
    uv = geometry.project(center3, pose)
    # 使用两个正交直径的平均投影估计尺度，歪相机也先经手眼映射。
    radius = material['top_radius_mm']
    projected = [np.linalg.norm(geometry.project(center3+delta, pose)-uv)
                 for delta in ([radius, 0, 0], [0, radius, 0])]
    scale = 36/max(1., sum(projected)/2)
    if not .15 <= scale <= 3:
        return []
    image = geometry.undistort(frame) if prepared is None else prepared
    image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
    detector=contour_first_top if geometry.c.get('contour_first',False) else material_top_circles
    rows = target_circles(image, material['color'], detector, color_mask, 36,
                          previous=uv*scale if predicted is not None else None)
    if not rows and predicted is not None:
        # 局部跟踪失败才重新搜索目标颜色连通域，不直接放宽圆心验收。
        rows = target_circles(image, material['color'], detector, color_mask, 36)
    points = []
    for row in rows:
        point = pixel_to_base((row['u']/scale, row['v']/scale), geometry.k, matrix, material['top_z_mm'])
        points.append(point[:2])
    return points


def detect_all(frame, geometry, pose, materials):
    """总览三色共享原图和去畸变；保持原始分辨率、各物料高度反解。"""
    if [frame.shape[1],frame.shape[0]] != geometry.c['image_size']:
        raise ValueError('DYNAMIC IMAGE SIZE')
    prepared=geometry.undistort(frame)
    return {str(color):detect(frame,geometry,pose,dict(material,color=str(color)),prepared=prepared)
            for color,material in materials.items()}


class DynamicPickService:
    def __init__(self, cameras, port, config=None, calibration_trial=False):
        self.cameras, self.port, self.config = cameras, port, config
        self.calibration_trial = calibration_trial
        self.session = None
        self.reader = None
        self.last_command = time.monotonic()

    def load(self):
        config = self.config
        if config is None:
            path = Path(os.getenv('SWUST_DYNAMIC_CONFIG', str(Path(__file__).with_name('dynamic_pick_calibration.json'))))
            config = json.loads(path.read_text(encoding='utf-8'))
        if config.get('schema') != 1 or config.get('mount_revision') != 'guide-forward-25-v1':
            raise ValueError('DYNAMIC MOUNT CAL')
        if config.get('calibration_trial') and not self.calibration_trial:
            raise ValueError('TRIAL CONFIG IS NOT FORMAL')
        for name in ('hand_eye_validated', 'timing_validated', 'swept_volume_validated', 'capture_validated'):
            if name == 'capture_validated' and self.calibration_trial and config.get('calibration_trial') is True:
                continue  # 仅专用单次试验允许尚无成功记录，其余验收保持不变。
            if config.get(name) is not True:
                raise ValueError('DYNAMIC NEED CAL: '+name)
        self.geometry = Geometry(config)
        self.limits = Limits(**config['limits'])
        if self.limits.max_frame_age > .12 or not .04 <= self.limits.close_seconds <= .4:
            raise ValueError('DYNAMIC TIME BUDGET')
        for name in ('camera_latency_seconds', 'feedback_latency_seconds', 'command_latency_seconds', 'encoder_latency_seconds'):
            if not math.isfinite(config[name]) or not 0 <= config[name] <= .1:
                raise ValueError('DYNAMIC LATENCY')
        self.settings = config
        # 默认使用受反馈附近步长约束的连续下降，旧配置可显式关闭对照。
        self.settings.setdefault('pipelined_descent', True)
        self.continuous = config.get('continuous_follow', False) is True
        lane = config.get('capture_lane')
        self.lane = CaptureLane(lane, self.geometry) if lane else None
        closure = config.get('closure_geometry')
        rolling=config.get('rolling_follow')
        if rolling:
            rates=np.asarray(rolling.get('axis_rates'),float)
            period=float(rolling.get('period_seconds',0))
            if (not self.continuous or not closure or rolling.get('validated') is not True
                    or rates.shape!=(3,) or not np.isfinite(rates).all() or np.any(rates<=0)
                    or rates[2]>400 or not .01<=period<=.08):
                raise ValueError('ROLLING FOLLOW NEED CAL')
            dwell=rolling.get('minimum_dwell_seconds')
            if dwell is not None and (not math.isfinite(dwell) or dwell<=0):
                raise ValueError('DWELL CAL')
        if lane and not closure:
            raise ValueError('CAPTURE LANE NEED CLOSURE CAL')
        if closure:
            if (closure.get('validated') is not True
                    or not 0 < closure['material_radius_mm'] < closure['open_radius_mm']
                    or not 0 < closure['center_tolerance_mm'] <= 3
                    or not np.isfinite([closure['material_radius_mm'], closure['open_radius_mm'],
                                        closure['center_tolerance_mm']]).all()):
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
        if self.closing:
            if getattr(self,'close_confirmation',False):
                if now-self.last_command > .5 or now-self.started_at > self.limits.timeout_seconds:
                    self.cancel()
                return
            # 给闭合及MCU收尾留出结果时限；V3闭合期间仍处理遥测与短程跟随。
            if now-self.close_sent_at > self.limits.close_seconds + .8:
                print('DYNAMIC close result timeout', flush=True)
                self.cancel()
        elif now-self.last_command > .5:
            self.cancel()

    def cancel(self):
        if self.session is not None and self.last_sequence is not None:
            self.port.write(packet(self.session, self.last_sequence, 3))
        self.close()

    def handle(self, command):
        fields = command.split(',')
        if fields[0] == '#A':
            if (len(fields) == 4 and self.session is not None and self.closing
                    and int(fields[1]) == self.session and int(fields[2]) == self.close_sequence
                    and fields[3] == 'ACCEPTED'):
                if not self.close_accepted:
                    self.close_accepted_at = time.monotonic()
                self.close_accepted = True
            return
        if fields[0] == '#X':
            if len(fields) == 3 and int(fields[1]) == self.session:
                print('DYNAMIC completed:', command, flush=True)
                self.close()
            return
        if fields[0] != '#D' or len(fields) != 11 or fields[-1] not in ('2', '3', '4', '5'):
            return
        self.last_decision = None  # 搜索/返回不沿用上一次跟随判断，避免日志伪装成新验收。
        session, seq, color = map(int, fields[1:4])
        stamp_ms = int(fields[4])
        pose = np.array([float(x) for x in fields[5:8]])
        ages = np.array([int(x)/1000. for x in fields[8:10]])
        now = time.monotonic()
        self.last_command = now
        try:
            if self.session != session:
                self.close()
                self.load()
                self.close_confirmation = fields[-1] in ('4', '5')
                from indexed_stop_pick import IndexedStopPick
                self.indexed = IndexedStopPick(self.settings.get('indexed_search'),self.geometry,self.limits) if fields[-1]=='5' else None
                if self.continuous and fields[-1] not in ('3', '4', '5'):
                    raise ValueError('DYNAMIC NEED NONBLOCKING MCU V3')
                self.session = session
                self.color = color
                self.last_sequence = None
                self.last_mcu_ms = None
                self.last_frame = None
                self.last_pose = None
                self.indexed_pose = None
                self.stable_since = None
                self.closing = False
                self.close_accepted = False
                self.started_at = now
                self.last_report = 0
                self.history = ArmPoseHistory(.12)
                orbit=self.settings.get('target_orbit')
                self.tracker = CircularTracker(self.limits,orbit) if orbit else Tracker(self.limits)
                from dynamic_inference import InferenceBackend
                self.backend = InferenceBackend(self.settings, detect)
                self.material = dict(self.settings['materials'][str(color)], color=str(color))
                self.reader = LatestFrame(self.cameras.material(), self.settings['camera_latency_seconds'])
                self.last_sequence = seq
                self.hold(session, seq)
                return  # 相机打开可能耗时；下一条新鲜遥测才建立时钟锚点。
            if color != self.color or not np.isfinite(pose).all() or np.any(ages < 0) or np.any(ages > .12):
                raise ValueError('DYNAMIC SESSION')
            if self.last_sequence is not None and not 0 < ((seq-self.last_sequence)&65535) < 32768:
                return
            self.last_sequence = seq
            # 不用MCU时间直接减Jetson时钟。锚定第一次包，在同一会话内用MCU差值。
            if self.last_mcu_ms is None:
                self.mcu_origin = stamp_ms
                self.host_origin = now-self.settings['feedback_latency_seconds']
            dt_mcu = ((stamp_ms-self.mcu_origin)&0xffffffff)/1000.
            feedback_time = self.host_origin+dt_mcu
            if not -.02 <= now-feedback_time <= .12:
                raise ValueError('DYNAMIC CLOCK')
            self.last_mcu_ms = stamp_ms
            if now-self.started_at > self.limits.timeout_seconds:
                raise ValueError('DYNAMIC TASK TIMEOUT')
            for name, value, age in zip(('push_mm', 'lift_mm'), pose[:2], ages):
                self.history.append_axis(name, feedback_time-age-self.settings['encoder_latency_seconds'], value)
            self.history.append_axis('yaw_deg', feedback_time, pose[2])
            self.indexed_pose = pose.copy()
            if self.closing and self.indexed is None:
                self.check_close_receipt(now)
                if self.continuous or self.close_confirmation:
                    self.closing_follow(session,seq,pose,now)
                return
            result = self.reader.snapshot(self.history.latest_common_time())
            if result is None:
                self.hold(session, seq)
                return
            stamp, frame = result
            if not 0 <= now-stamp <= self.limits.max_frame_age:
                self.hold(session, seq)
                return
            if stamp == self.last_frame:
                return  # 重复图不推进验收，也不续期旧指令；由MCU独立看门狗兜底。
            try:
                exposure = self.history.at(stamp)
            except ValueError:
                self.hold(session, seq)
                return
            self.last_frame = stamp
            capture_pose = [exposure[k] for k in ('push_mm', 'lift_mm', 'yaw_deg')]
            previous = None
            if self.tracker.stamp is not None and stamp-self.tracker.stamp > self.limits.max_frame_age:
                # 丢失期间停止旧预测；在本次任务总超时内重新识别并重新积累稳定证据。
                self.tracker.reset()
                self.last_pose = None
                self.stable_since = None
            if self.indexed is None and self.tracker.count >= 3 and stamp >= self.tracker.stamp:
                previous = self.tracker.predict(stamp)
            self.overview_points = None
            if self.indexed is not None and self.indexed.overview_pending:
                # 移向总览位时不反复传三色图；曝光时和当前姿态均到位才做总览。
                goal=self.indexed.overview_pose
                arrived=all(np.max(np.abs(np.asarray(q)-goal)/[2.,1.,.8])<=1
                            for q in (capture_pose,pose))
                if arrived:
                    self.overview_points = self.backend.detect_all(frame,self.geometry,capture_pose)
                candidates = (self.overview_points or {}).get(str(self.color),[])
            else:
                candidates = self.backend.detect(frame, self.geometry, capture_pose, self.material, previous)
            now = time.monotonic()
            if now-stamp > self.limits.max_frame_age:
                self.hold(session,seq)
                return
            if self.indexed is not None:
                self.indexed_command(session,seq,pose,stamp,candidates,now)
                return
            # 返回动作也通过同一三轴目标协议；无目标时不能卡在左侧等下一圈。
            # 多候选不猜颜色身份，按丢失处理。恢复过程中不接受新目标打断抬升。
            lane_candidate = None
            if candidates and (previous is not None or len(candidates) == 1):
                lane_candidate = min(candidates, key=lambda p: np.linalg.norm(p-previous)) if previous is not None else candidates[0]
                if previous is not None and np.linalg.norm(lane_candidate-previous)>self.limits.max_prediction_error:
                    lane_candidate = None  # 不用关联失败的候选续期目标可见时间。
            if self.lane is not None and self.lane_move(session, seq, pose, now, stamp, lane_candidate):
                return
            if not candidates:
                self.hold(session, seq)
                return
            # 多个同色候选且没有历史时不随意选一个；已有目标按基座距离关联。
            if previous is None and len(candidates) != 1:
                self.hold(session, seq)
                return
            point = min(candidates, key=lambda p: np.linalg.norm(p-previous)) if previous is not None else candidates[0]
            if previous is not None and np.linalg.norm(point-previous) > self.limits.max_prediction_error:
                self.hold(session, seq)
                return
            fresh = self.tracker.observe(str(color), stamp, point, now)
            if not fresh:
                self.hold(session, seq)
                return
            self.command(session, seq, pose, feedback_time, stamp)
        except (OSError, ValueError, KeyError, TypeError, cv2.error) as exc:
            print('DYNAMIC abort:', str(exc), flush=True)
            self.port.write(packet(session, seq, 3))
            self.close()

    def indexed_command(self, session, seq, pose, stamp, candidates, now):
        """V5独立停留抓取，不进入连续运动截获/预测下降分支。"""
        if self.closing:
            self.check_close_receipt(now)
        complete = (self.closing and self.close_accepted and
                    stamp >= self.close_accepted_at+self.limits.close_seconds)
        decision = self.indexed.step(pose,stamp,candidates,now,self.material,self.closing,complete,getattr(self,"overview_points",None))
        if decision is None: return
        action,goal = decision
        command=packet(session,seq,action,goal,(now-stamp)*1000,self.limits.close_seconds*1000)
        self.port.write(command)
        self.last_goal=goal.copy()
        self.last_decision=dict(phase=self.indexed.phase,search_index=int(self.indexed.index),
                                visited=sorted(self.indexed.visited),close_requested=action==2,
                                overview_reason=self.indexed.overview_reason,
                                overview_colors=self.indexed.overview_colors)
        if action==5:
            self.closing=False; self.close_accepted=False
        elif action==2:
            self.closing=True;self.close_accepted=self.close_retried=False
            self.close_packet=command;self.close_sequence=seq;self.close_sent_at=now
            self.close_grasp_z=self.material['grasp_z_mm']

    def check_close_receipt(self, now):
        """只重发原编号、原目标，且不刷新原图像年龄；超出时效就中止。

        MCU只接受最近8条遥测的编号且只执行一次，重传不能把旧截获点变成新目标。
        有ACCEPTED后不再重发闭爪；连续模式由closing_follow继续发短程跟随。
        """
        if self.close_accepted:
            return
        elapsed = now-self.close_sent_at
        if elapsed > .12:
            raise ValueError('DYNAMIC CLOSE NOT ACCEPTED')
        if elapsed >= .06 and not self.close_retried:
            self.port.write(self.close_packet)
            self.close_retried = True

    def closing_follow(self, session, seq, pose, now):
        """闭合期间保持高度、继续小幅跟随；夹指遮挡只允许短时沿原目标预测。

        不能把夹指或侧壁的新候选直接当物块；必须与历史预测关联。
        图像断供超过原时效即中止，不能凭预测不断续期旧目标。
        """
        if not getattr(self,'close_confirmation',False) and now > self.close_sent_at+self.limits.close_seconds+.04:
            return  # 已到预计闭合终点，等MCU结果，不能持续拖着夹住的物块移动。
        self._closing_follow_update(session,seq,pose,now)

    def _closing_follow_update(self, session, seq, pose, now):
        """一次新图关联与短程跟随；V4完成握手不使用仿真的接触真值。"""
        observed = False
        result=self.reader.snapshot(self.history.latest_common_time())
        if result is not None:
            stamp,frame=result
            if stamp!=self.last_frame and 0<=now-stamp<=self.limits.max_frame_age:
                exposure=self.history.at(stamp)
                capture_pose=[exposure[k] for k in ('push_mm','lift_mm','yaw_deg')]
                predicted=self.tracker.predict(stamp)
                points=self.backend.detect(frame,self.geometry,capture_pose,self.material,predicted)
                self.last_frame=stamp
                point=associate_closing_target(self.tracker,stamp,points)
                if point is not None:
                    # 检测结束后的真实年龄也须验收；2mm仅用于开始闭合。
                    observed = self.tracker.observe(str(self.color),stamp,point,time.monotonic())
        now = time.monotonic()  # 闭口识别也必须计入耗时，不能用检测前时间发旧指令。
        if self.tracker.count<3 or now-self.tracker.stamp>self.limits.max_frame_age:
            raise ValueError('DYNAMIC CLOSE TARGET LOST')
        # 只用闭合结束之后曝光且本次成功关联的新图作完成依据。
        # 当前夹爪无接触传感器：这里只确认视觉对中，不声称检测到了夹持力。
        tool = self.geometry.tool(pose)[:3,3]
        if (getattr(self,'close_confirmation',False) and self.close_accepted and observed
                and self.tracker.stamp >= self.close_accepted_at+self.limits.close_seconds
                and np.linalg.norm(self.tracker.predict(now)-tool[:2]) <= self.limits.capture_error
                and abs(tool[2]-self.close_grasp_z) <= self.limits.height_tolerance):
            self.port.write(packet(session,seq,4,pose,(now-self.tracker.stamp)*1000,0))
            self.last_decision=dict(phase='close_visual_confirmed')
            return
        future=self.intercept_xy(pose, now)
        goal=self.geometry.inverse(future,self.close_grasp_z,pose[2])
        if not self.geometry.corridor(pose,goal):
            raise ValueError('DYNAMIC CLOSE FOLLOW LIMIT')
        # 合法目标较远时按MCU原短程范围逐包追赶，不放大速度或关节边界。
        # 所有轴共用比例，保持朝向目标的关节空间方向；不能独立裁剪扭曲路径。
        delta=goal-pose
        fraction=1./max(1.,float(np.max(np.abs(delta)/[8.,1.5,3.])))
        goal=pose+delta*fraction
        self.last_decision=dict(phase='closing_follow',target_age_ms=(now-self.tracker.stamp)*1000,
                                bounded_step=fraction<1.,goal=goal.tolist())
        self.port.write(packet(session,seq,1,goal,(now-self.tracker.stamp)*1000,0))
        self.last_goal=goal.copy()

    def hold(self, session, sequence):
        if getattr(self,'indexed',None) is not None and getattr(self,'indexed_pose',None) is not None:
            action,goal=self.indexed.retreat(self.indexed_pose)
            self.port.write(packet(session,sequence,action,goal))
            self.closing=False;self.close_accepted=False
            return
        self.stable_since = None
        self.last_goal = None
        self.port.write(packet(session, sequence, 0))

    def estimate_tool_xy(self, tool, velocity, age):
        """反馈间隙的有限外推，不把上一段速度延长到已发送目标之外。

        这是名义估计，不声称驱动已执行目标；无已知目标时直接使用反馈。
        连续模式使用该估计，旧配置保持原行为便于独立对照。
        """
        if not self.continuous or not self.settings.get('bounded_tool_prediction',False):
            return tool[:2]+velocity*max(0,age)
        goal=getattr(self,'last_goal',None)
        if goal is None:return tool[:2].copy()
        remaining=self.geometry.tool(goal)[:2,3]-tool[:2]
        delta=velocity*max(0,age)
        return tool[:2]+np.clip(delta,np.minimum(remaining,0),np.maximum(remaining,0))

    def intercept_xy(self, pose, now, closing_seconds=0):
        """有限角速度的短时截获；400°/s为固件指令上限，不代表负载实测速度。

        迭代估算转到运动目标所需时间，和传输、闭口时间相加；没有把转盘
        绕盘心的角速度直接当成机械臂角速度。超出Tracker时域仍拒绝外推。
        """
        lead=self.settings['command_latency_seconds']
        rolling=self.settings.get('rolling_follow') if self.continuous else None
        if rolling:
            if rolling.get('validated') is not True:
                raise ValueError('ROLLING FOLLOW NEED CAL')
            # 目标被保持到下一包，不只瞄准包刚生效的瞬间。
            lead+=float(rolling['period_seconds'])/2
        travel=0.
        for _ in range(3):
            point=self.tracker.predict(now+lead+travel+closing_seconds)
            angle=self.geometry.inverse(point,self.material['grasp_z_mm'],pose[2])[2]
            travel=abs(angle-pose[2])/400.
        return self.tracker.predict(now+lead+travel+closing_seconds)

    def lane_move(self, session, seq, pose, now, stamp, candidate=None):
        old_phase = self.lane.phase
        goal = self.lane.step(pose, now, candidate)
        if self.lane.phase != old_phase:
            print('DYNAMIC lane=%s reason=%s' % (self.lane.phase, self.lane.reason), flush=True)
        if goal is None:
            return False
        self.stable_since = None
        self.last_pose = None
        # 只清除已过时的运动估计；会话所需颜色不变。越界后的入口等待由lane
        # 保留，不能保留一整圈旧速度冒充新鲜观测，目标回来仍需新图重新锁定。
        self.tracker.reset()
        if not self.geometry.corridor(pose, goal):
            raise ValueError('CAPTURE LANE RETURN LIMIT')
        goal = pose + np.clip(goal-pose, [-24,-10,-10], [24,10,10])
        self.port.write(packet(session,seq,1,goal,(now-stamp)*1000,0))
        self.last_goal=goal.copy()
        return True

    def command(self, session, seq, pose, feedback_time, image_stamp):
        now = time.monotonic()  # 检测耗时纳入图像年龄，禁止以处理结束时间刷新旧观测。
        if now-image_stamp > self.limits.max_frame_age:
            self.hold(session, seq)
            return
        current = self.tracker.predict(now)
        tool = self.geometry.tool(pose)[:3, 3]
        velocity = np.zeros(2)
        dt = .04
        if self.last_pose is not None:
            old_time, old_tool = self.last_pose
            dt = feedback_time-old_time
            if dt <= 0 or dt > .12:
                self.hold(session, seq)
                self.last_pose = (feedback_time, tool)
                return
            velocity = (tool[:2]-old_tool[:2])/dt
        self.last_pose = (feedback_time, tool)
        xy = self.estimate_tool_xy(tool,velocity,now-feedback_time)
        aligned = np.linalg.norm(current-xy) <= self.limits.capture_error
        matched = np.linalg.norm(self.tracker.velocity-velocity) <= self.limits.capture_relative_speed
        if aligned and matched:
            if self.stable_since is None:
                self.stable_since = now
        else:
            self.stable_since = None
        stable = aligned if self.continuous else (
            self.stable_since is not None and now-self.stable_since >= self.limits.stable_seconds)
        parallel_clear = self.continuous and descent_clear(
            self.settings.get('parallel_descent'), current-xy, self.tracker.velocity-velocity,
            self.settings['command_latency_seconds']+min(max(dt,0),.08))
        # 开爪可在经过验证的入口余量内追踪下降；闭合仍要求原capture_error。
        # 禁止把较宽入口余量用于闭口或抓取成功判断。
        floor = self.material['grasp_z_mm'] + (0 if stable or parallel_clear else self.limits.approach_clearance)
        z = tool[2]
        recovering = not (stable or parallel_clear) and z < floor-self.limits.height_tolerance
        if recovering:
            # 低位失配先竖直退回净空，不能贴着相邻物块横扫追赶。
            z = min(floor, z+self.limits.descent_rate*min(dt, .08))
        elif np.linalg.norm(current-xy) <= self.limits.approach_error:
            descent_origin=z
            if self.continuous and self.settings.get('pipelined_descent',False):
                previous_goal=getattr(self,'last_goal',None)
                if previous_goal is not None:
                    # 反馈可能尚未反映上一条下降命令。继续推进已发出的下降
                    # 轨迹，避免每次都从旧反馈重新走同一小步、实际速度减半。
                    # 后面的关节步长仍限于反馈附近10mm；不无限累积欠行程。
                    planned_z=self.geometry.tool(previous_goal)[2,3]
                    descent_origin=min(z,max(floor,planned_z))
            z = min(z, max(floor, descent_origin-self.limits.descent_rate*min(dt, .08)))
        lead = self.settings['command_latency_seconds']
        close = stable and abs(tool[2]-self.material['grasp_z_mm']) <= self.limits.height_tolerance
        self.last_decision=dict(parallel_descent_clear=bool(parallel_clear),error_mm=float(np.linalg.norm(current-xy)),aligned=bool(aligned),height_mm=float(tool[2]),close_requested=bool(close),rejection=None)
        self.last_decision.update(slow_count=self.tracker.slow_count,stop_earliest=self.tracker.stop_earliest,
                                  target_speed=float(np.linalg.norm(self.tracker.velocity)))
        rolling=self.settings.get('rolling_follow') if self.continuous else None
        if close and rolling and rolling.get('minimum_dwell_seconds') is not None:
            finish=now+lead+self.limits.close_seconds+float(rolling['period_seconds'])
            if not self.tracker.closure_window_safe(finish,rolling['minimum_dwell_seconds']):
                close=False
                self.last_decision['rejection']='restart_window'
        future = self.intercept_xy(pose,now,self.limits.close_seconds if close and not rolling else 0)
        if recovering:
            future = tool[:2]
            if self.settings.get('pipelined_descent',False) and getattr(self,'last_goal',None) is not None:
                # 低位退让只抬升，保留已下发的水平终点。用延迟反馈坐标
                # 重新下发“保持”会把正在跟随的机构往回拉，形成反复回摆。
                future=self.geometry.tool(self.last_goal)[:2,3]
        goal = self.geometry.inverse(future, z, pose[2])
        # 每包小步更新，始终保留三轴同时运动；极端跳变先保持。
        if not self.geometry.corridor(pose, goal):
            if self.lane is not None:
                self.lane.recover('inverse target outside joint box')
                self.lane_move(session,seq,pose,now,image_stamp)
                return
            self.hold(session, seq)
            return
        if not close:
            goal = pose + np.clip(goal-pose, [-24, -10, -10], [24, 10, 10])
        if close and (abs(goal[0]-pose[0]) > 8 or abs(goal[2]-pose[2]) > 3):
            self.last_decision['rejection']='close_short_step'
            close = False  # 截获距离超过MCU短程范围，继续跟随，不能冲过去夹。
            goal = self.geometry.inverse(self.tracker.predict(now+lead), z, pose[2])
        closure = self.settings.get('closure_geometry')
        if close and closure:
            if closure.get('validated') is not True:
                raise ValueError('CLOSURE NEED CAL')
            path_clear = (rolling_closure_path_clear(self.geometry,pose,self.tracker,
                    now+lead,self.limits.close_seconds,float(rolling['period_seconds']),
                    closure['material_radius_mm'],closure['open_radius_mm'],closure['center_tolerance_mm'],
                    rolling['axis_rates']) if rolling else closure_path_clear(self.geometry, pose, goal, self.tracker,
                    now+lead, self.limits.close_seconds, closure['material_radius_mm'],
                    closure['open_radius_mm'], closure['center_tolerance_mm']))
            if not path_clear:
                close = False
                self.last_decision['rejection']='closure_path'
                # 闭口路径不满足时继续跟随，不执行截获闭爪。
                goal = self.geometry.inverse(self.tracker.predict(now+lead), z, pose[2])
                goal = pose + np.clip(goal-pose, [-24,-10,-10], [24,10,10])
        command = packet(session, seq, 2 if close else 1, goal,
                         (now-image_stamp)*1000, self.limits.close_seconds*1000)
        self.port.write(command)
        self.last_goal=goal.copy()
        if close:
            self.close_packet = command
            self.close_sequence = seq
            self.close_sent_at = now
            self.close_accepted = self.close_retried = False
            self.close_grasp_z = self.material['grasp_z_mm']
        if close or now-getattr(self, 'last_report', 0) >= .25:
            print('DYNAMIC session=%d seq=%d phase=%s age_ms=%.1f error_mm=%.2f relative_mm_s=%.2f pose=%s goal=%s yaw=pwm_estimated' %
                  (session, seq, 'close' if close else 'follow-descend', (now-image_stamp)*1000,
                   np.linalg.norm(current-xy), np.linalg.norm(self.tracker.velocity-velocity),
                   pose.tolist(), goal.tolist()), flush=True)
            self.last_report = now
        self.closing = close
