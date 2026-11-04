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
from arm_pose_history import ArmPoseHistory
from dynamic_grasp import Limits, Tracker, pixel_to_base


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


def detect(frame, geometry, pose, material, predicted=None):
    """按实际投影尺寸归一化至36px再调用现有圆检测；恢复全幅坐标后再投影。
    大尺寸近景不会被旧算法的65px半径上限丢掉。完整圆验证失败则保持，不猜中心。
    """
    from recognition import material_top_circles, color_mask
    from material_circle_fast import target_circles
    height, width = frame.shape[:2]
    if [width, height] != geometry.c['image_size']:
        raise ValueError('DYNAMIC IMAGE SIZE')
    matrix = geometry.camera(pose)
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
    image = cv2.undistort(frame, geometry.k, geometry.distortion)
    image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
    rows = target_circles(image, material['color'], material_top_circles, color_mask, 36,
                          previous=uv*scale if predicted is not None else None)
    points = []
    for row in rows:
        point = pixel_to_base((row['u']/scale, row['v']/scale), geometry.k, matrix, material['top_z_mm'])
        points.append(point[:2])
    return points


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
            # 闭爪执行期间MCU可能阻塞等待PWM，不能按普通40ms遥测频率误判失联。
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
                self.close_accepted = True
            return
        if fields[0] == '#X':
            if len(fields) == 3 and int(fields[1]) == self.session:
                print('DYNAMIC completed:', command, flush=True)
                self.close()
            return
        if fields[0] != '#D' or len(fields) != 11 or fields[-1] != '2':
            return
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
                self.session = session
                self.color = color
                self.last_sequence = None
                self.last_mcu_ms = None
                self.last_frame = None
                self.last_pose = None
                self.stable_since = None
                self.closing = False
                self.close_accepted = False
                self.started_at = now
                self.last_report = 0
                self.history = ArmPoseHistory(.12)
                self.tracker = Tracker(self.limits)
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
            if self.closing:
                self.check_close_receipt(now)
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
            if self.tracker.count >= 3 and stamp >= self.tracker.stamp:
                previous = self.tracker.predict(stamp)
            candidates = self.backend.detect(frame, self.geometry, capture_pose, self.material, previous)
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

    def check_close_receipt(self, now):
        """只重发原编号、原目标，且不刷新原图像年龄；超出时效就中止。

        MCU只接受最近8条遥测的编号且只执行一次，重传不能把旧截获点变成新目标。
        有ACCEPTED后只等结果，不再发任何运动目标。
        """
        if self.close_accepted:
            return
        elapsed = now-self.close_sent_at
        if elapsed > .12:
            raise ValueError('DYNAMIC CLOSE NOT ACCEPTED')
        if elapsed >= .06 and not self.close_retried:
            self.port.write(self.close_packet)
            self.close_retried = True

    def hold(self, session, sequence):
        self.stable_since = None
        self.port.write(packet(session, sequence, 0))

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
        xy = tool[:2]+velocity*max(0, now-feedback_time)
        aligned = np.linalg.norm(current-xy) <= self.limits.capture_error
        matched = np.linalg.norm(self.tracker.velocity-velocity) <= self.limits.capture_relative_speed
        if aligned and matched:
            if self.stable_since is None:
                self.stable_since = now
        else:
            self.stable_since = None
        stable = self.stable_since is not None and now-self.stable_since >= self.limits.stable_seconds
        floor = self.material['grasp_z_mm'] + (0 if stable else self.limits.approach_clearance)
        z = tool[2]
        recovering = not stable and z < floor-self.limits.height_tolerance
        if recovering:
            # 低位失配先竖直退回净空，不能贴着相邻物块横扫追赶。
            z = min(floor, z+self.limits.descent_rate*min(dt, .08))
        elif np.linalg.norm(current-xy) <= self.limits.approach_error:
            z = min(z, max(floor, z-self.limits.descent_rate*min(dt, .08)))
        lead = self.settings['command_latency_seconds']
        close = stable and abs(tool[2]-self.material['grasp_z_mm']) <= self.limits.height_tolerance
        future = self.tracker.predict(now+lead+(self.limits.close_seconds if close else 0))
        if recovering:
            future = tool[:2]
        goal = self.geometry.inverse(future, z, pose[2])
        # 每包小步更新，始终保留三轴同时运动；极端跳变先保持。
        if not self.geometry.corridor(pose, goal):
            self.hold(session, seq)
            return
        if not close:
            goal = pose + np.clip(goal-pose, [-24, -10, -10], [24, 10, 10])
        if close and (abs(goal[0]-pose[0]) > 8 or abs(goal[2]-pose[2]) > 3):
            close = False  # 截获距离超过MCU短程范围，继续跟随，不能冲过去夹。
            goal = self.geometry.inverse(self.tracker.predict(now+lead), z, pose[2])
        command = packet(session, seq, 2 if close else 1, goal,
                         (now-image_stamp)*1000, self.limits.close_seconds*1000)
        self.port.write(command)
        if close:
            self.close_packet = command
            self.close_sequence = seq
            self.close_sent_at = now
            self.close_accepted = self.close_retried = False
        if close or now-getattr(self, 'last_report', 0) >= .25:
            print('DYNAMIC session=%d seq=%d phase=%s age_ms=%.1f error_mm=%.2f relative_mm_s=%.2f pose=%s goal=%s yaw=pwm_estimated' %
                  (session, seq, 'close' if close else 'follow-descend', (now-image_stamp)*1000,
                   np.linalg.norm(current-xy), np.linalg.norm(self.tracker.velocity-velocity),
                   pose.tolist(), goal.tolist()), flush=True)
            self.last_report = now
        self.closing = close
