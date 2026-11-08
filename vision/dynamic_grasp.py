"""随动相机动态抓取规划核心。

输入必须是拍摄时刻、去畸变后的目标及同期机械臂姿态。目标先转换到固定
机械臂基座坐标，再估计运动；不能直接对随动相机的像素求速度。
本模块不打开串口。执行端必须支持有时效的三轴目标，并报告实际到位和夹持结果。
未标定时可以回放/仿真，禁止将软件估算位置当作实测反馈发送给执行端。
"""
import math
import uuid
from enum import Enum
import numpy as np


class Phase(Enum):
    SEARCH = 'search'
    FOLLOW = 'follow'
    DESCEND = 'descend'
    CLOSE = 'close'
    LIFT = 'lift'
    TRANSFER = 'transfer'
    RELEASE = 'release'
    DONE = 'done'
    ABORT = 'abort'


def pixel_to_base(uv, intrinsic, base_from_camera, plane_z):
    """针孔射线与物块顶面相交；外参必须由拍摄时刻的三轴姿态计算。"""
    k=np.asarray(intrinsic,dtype=float);t=np.asarray(base_from_camera,dtype=float)
    if k.shape!=(3,3) or t.shape!=(4,4) or not np.isfinite(k).all() or not np.isfinite(t).all():
        raise ValueError('相机参数无效')
    ray=t[:3,:3] @ np.linalg.solve(k,np.array([uv[0],uv[1],1.0]))
    origin=t[:3,3]
    if abs(ray[2])<1e-8: raise ValueError('视线平行于目标平面')
    distance=(plane_z-origin[2])/ray[2]
    if not math.isfinite(distance) or distance<=0: raise ValueError('目标不在相机前方')
    point=origin+distance*ray
    if not np.isfinite(point).all(): raise ValueError('目标坐标无效')
    return point


class Limits:
    """实测控制参数；不依赖Jetson Python 3.6未内置的dataclasses。"""
    def __init__(self, max_frame_age, max_prediction, max_target_speed,
                 max_prediction_error, capture_error, capture_relative_speed,
                 stable_seconds, close_seconds, timeout_seconds, lift_clearance,
                 approach_error, descent_rate, approach_clearance, height_tolerance):
        values = locals().copy()
        values.pop('self')
        self.__dict__.update(values)
        self._validate()

    def _validate(self):
        if not all(math.isfinite(v) and v > 0 for v in vars(self).values()):
            raise ValueError('所有控制参数必须为有限正数')
        if self.approach_error < self.capture_error:
            raise ValueError('接近范围不能小于夹持范围')
        if self.max_prediction < self.max_frame_age + self.close_seconds:
            raise ValueError('预测范围不足以覆盖观测延迟与闭爪时间')


class Tracker:
    """固定基座坐标系中的短时匀速预测；超时/换目标/跳点均重新锁定。"""
    def __init__(self,limits):
        self.limits=limits;self.reset()

    def reset(self):
        self.identity=None;self.point=None;self.velocity=np.zeros(2);self.stamp=None;self.count=0
        self.stopped=False;self.slow_count=0
        self.motion_seen=False;self.stop_earliest=None;self.last_motion_start=None;self.stop_anchor=None

    def observe(self,identity,stamp,point,now):
        point=np.asarray(point,dtype=float)
        if point.shape!=(2,) or not np.isfinite(point).all() or not math.isfinite(stamp) or not math.isfinite(now):
            self.reset();return False
        if not 0<=now-stamp<=self.limits.max_frame_age:
            self.reset();return False
        if self.stamp is not None and stamp<=self.stamp:
            return False  # 重复帧/乱序帧不能增加稳定次数。
        if identity!=self.identity or self.stamp is None or stamp-self.stamp>self.limits.max_frame_age:
            self.reset();self.identity=identity
        else:
            dt=stamp-self.stamp;speed=(point-self.point)/dt
            prediction=self.point+self.velocity*dt
            if np.linalg.norm(speed)>self.limits.max_target_speed or (self.count>=3 and np.linalg.norm(point-prediction)>self.limits.max_prediction_error):
                self.reset();return False
            # 转盘会间歇停止，不能按6~10秒一圈持续外推。
            # 两帧低速确认停转后立即清除旧速度，不让低通滤波拖着夹爪继续走。
            slow=np.linalg.norm(speed)<=self.limits.capture_relative_speed
            if self.stop_anchor is not None and np.linalg.norm(point-self.stop_anchor)>self.limits.max_prediction_error:
                # 已明显离开停点才结束这次停顿。相机随动引起的小幅检测抖动
                # 不能反复重置停顿起点，把接近结束的停顿伪装成刚开始。
                self.stop_anchor=None;self.stop_earliest=None
            if slow and self.stop_anchor is None:
                # 停止最早发生于上一张仍在运动的观测之后；不能从当前接收时刻计时。
                self.stop_earliest=self.last_motion_start if self.motion_seen else None
                self.stop_anchor=point.copy()
            if not slow and self.stop_anchor is None:
                self.motion_seen=True;self.last_motion_start=self.stamp
            self.slow_count=self.slow_count+1 if slow else 0
            self.stopped=self.slow_count>=2
            self.velocity=np.zeros(2) if self.stopped else (speed if self.count==1 else .5*self.velocity+.5*speed)
        self.point=point;self.stamp=stamp;self.count+=1
        return self.count>=3

    def predict(self,when):
        if self.count<3 or not 0<=when-self.stamp<=self.limits.max_prediction:
            raise ValueError('预测超出已验证时域')
        return self.point+self.velocity*(when-self.stamp)

    def closure_window_safe(self, finish, minimum_dwell):
        """间歇盘停顿末端不启动闭爪；下限须由实际盘标定，不能当成精确周期。

        第一次看见已静止目标无法知道它已停多久，故不猜剩余时间。
        正在运动不增加稳定等待，仍由原短时轨迹/时效/误差条件验收。
        """
        if not math.isfinite(minimum_dwell) or minimum_dwell<=0:
            raise ValueError('DWELL CAL')
        if self.count<3 or not math.isfinite(finish) or not 0<=finish-self.stamp<=self.limits.max_prediction:
            return False
        return self.stop_anchor is None or (self.stop_earliest is not None
                                     and finish<self.stop_earliest+minimum_dwell)


class CircularTracker(Tracker):
    """已标定圆心的短时角速度预测，仅供验证后的轨道配置使用。

    保留观测半径，不将检测点强制吸附到标称radius_mm；后者是轨道标定
    元数据，不是消除径向误差的依据。停转、跳点和图像时效仍由基类验收。
    """
    def __init__(self, limits, orbit):
        if orbit.get('validated') is not True:raise ValueError('ORBIT NEED CAL')
        self.center=np.asarray(orbit['center_xy_mm'],float)
        self.radius=float(orbit['radius_mm'])
        if self.center.shape!=(2,) or not np.isfinite(self.center).all() or not math.isfinite(self.radius) or self.radius<=0:
            raise ValueError('ORBIT CONFIG')
        super().__init__(limits)

    def reset(self):
        super().reset();self.omega=0.

    def observe(self,identity,stamp,point,now):
        old_point=None if self.point is None else self.point.copy()
        old_stamp=self.stamp;old_count=self.count;old_omega=self.omega
        ready=super().observe(identity,stamp,point,now)
        if self.stamp!=stamp or self.count<2:return ready
        if old_point is not None and old_stamp is not None and stamp>old_stamp:
            a=old_point-self.center;b=self.point-self.center
            if min(np.linalg.norm(a),np.linalg.norm(b))<1e-6:
                self.reset();return False
            speed=math.atan2(a[0]*b[1]-a[1]*b[0],float(np.dot(a,b)))/(stamp-old_stamp)
            self.omega=0. if self.stopped else (speed if old_count==1 else .5*old_omega+.5*speed)
            self.velocity=self.omega*np.array([-b[1],b[0]])
        return ready

    def predict(self,when):
        # 沿用原时效验收；不把圆周模型当作延长丢图时间的理由。
        super().predict(when)
        angle=self.omega*(when-self.stamp);c,s=math.cos(angle),math.sin(angle)
        return self.center+np.array([[c,-s],[s,c]]).dot(self.point-self.center)


class DynamicGrasp:
    """动态抓取协调器，坐标为基座毫米、Z向上；不直接访问电机。

    adapter.track(xy,z,velocity,expires)必须原子更新三轴目标，支持覆盖与失效保持。
    corridor_clear(feedback,xy,z)必须检查当前到目标的扫掠路径，含料盘/相邻物块。
    close/raise_clear/transfer/release接收唯一command_id；反馈completed_id只确认
    对应动作完成。hold必须取消旧轨迹，不能仅停止发送。普通PWM夹爪以插值完成
    回报闭爪动作，不声称存在夹持传感器。Z值与升降电机向下为正的坐标由适配器转换。
    feedback包含stamp、xy、velocity、z、completed_id；stamp与now使用同一时钟。
    """
    def __init__(self, limits, adapter):
        self.limits = limits
        self.adapter = adapter
        self.tracker = Tracker(limits)
        self.phase = Phase.SEARCH
        self.started = None
        self.reason = ''

    def start(self, now, target_z):
        if not self.adapter.calibrated or not self.adapter.tracking_supported:
            raise ValueError('需要随动相机标定和三轴连续跟踪执行接口')
        if not math.isfinite(now) or not math.isfinite(target_z):
            raise ValueError('时间或目标高度无效')
        if self.adapter.safe_z < target_z + self.limits.approach_clearance:
            raise ValueError('安全高度不足以覆盖接近净空')
        if self.started is not None and self.phase not in (Phase.DONE, Phase.ABORT):
            raise ValueError('上一抓取任务尚未结束')
        self.tracker.reset()
        self.phase = Phase.SEARCH
        self.started = self.last_tick = now
        self.target_z = target_z
        self.stable_since = self.last_evidence = None
        self.close_started = None
        self.command_id = None
        self.command_time = None
        self.session = uuid.uuid4().hex
        self.command_number = 0
        self.reason = ''

    def abort(self, reason):
        self.adapter.hold()
        self.phase = Phase.ABORT
        self.reason = reason

    def _issue(self, phase, now, operation, *args):
        self.command_number += 1
        self.command_id = '%s:%d' % (self.session, self.command_number)
        self.command_time = now
        operation(*args, command_id=self.command_id)
        self.phase = phase

    def _completed(self, feedback):
        return (self.command_id is not None
                and feedback.get('completed_id') == self.command_id
                and feedback['stamp'] > self.command_time)

    def _feedback_valid(self, now, feedback):
        try:
            return (0 <= now - feedback['stamp'] <= self.limits.max_frame_age
                    and math.isfinite(feedback['z'])
                    and np.shape(feedback['xy']) == (2,)
                    and np.shape(feedback['velocity']) == (2,)
                    and np.isfinite(feedback['xy']).all()
                    and np.isfinite(feedback['velocity']).all())
        except (KeyError, TypeError, ValueError):
            return False

    def tick(self, now, feedback, observation=None):
        if self.started is None:
            raise ValueError('尚未启动抓取任务')
        if self.phase in (Phase.DONE, Phase.ABORT):
            return self.phase
        if not math.isfinite(now) or now < self.last_tick:
            self.abort('控制时间无效或倒退')
            return self.phase
        dt = min(now - self.last_tick, self.limits.max_frame_age)
        self.last_tick = now
        if now - self.started > self.limits.timeout_seconds:
            self.abort('抓取超时')
            return self.phase
        if not self._feedback_valid(now, feedback):
            self.abort('执行反馈过期或无效')
            return self.phase

        fresh_observation = False
        if observation is not None and self.phase in (Phase.SEARCH, Phase.FOLLOW, Phase.DESCEND, Phase.CLOSE):
            identity, stamp, xy = observation
            # 重复和乱序观测不更新速度、不增加稳定时间，也不误报目标丢失。
            if self.tracker.stamp is None or stamp > self.tracker.stamp:
                fresh_observation = True
                ready = self.tracker.observe(identity, stamp, xy, now)
                if not ready and self.phase != Phase.SEARCH:
                    self.abort('目标切换、跳点或观测无效')
                    return self.phase
        if self.phase == Phase.SEARCH:
            if self.tracker.count < 3:
                return self.phase
            self.phase = Phase.FOLLOW

        if self.phase in (Phase.FOLLOW, Phase.DESCEND, Phase.CLOSE):
            if self.tracker.stamp is None or now - self.tracker.stamp > self.limits.max_frame_age:
                self.abort('视觉帧过期')
                return self.phase
            try:
                current = self.tracker.predict(now)
                future = self.tracker.predict(now + self.limits.close_seconds)
            except ValueError as exc:
                self.abort(str(exc))
                return self.phase
            velocity = np.asarray(feedback['velocity'])
            # 位置指令和验收均以当前时刻为准；未来夹持比较双方同一时刻的位置。
            actual = np.asarray(feedback['xy']) + velocity * (now - feedback['stamp'])
            error = np.linalg.norm(actual - current)
            future_error = np.linalg.norm(actual + velocity * self.limits.close_seconds - future)
            matched = np.linalg.norm(velocity - self.tracker.velocity) <= self.limits.capture_relative_speed
            aligned = error <= self.limits.capture_error and future_error <= self.limits.capture_error
            evidence = (self.tracker.stamp, feedback['stamp'])
            if not (aligned and matched):
                self.stable_since = None
            elif fresh_observation and (self.last_evidence is None or feedback['stamp'] > self.last_evidence[1]):
                if self.stable_since is None:
                    self.stable_since = now
                self.last_evidence = evidence
            stable = (fresh_observation and self.stable_since is not None
                      and now - self.stable_since >= self.limits.stable_seconds)

            z = feedback['z']
            if self.phase != Phase.CLOSE:
                # 边前推边下降：只要求进入已验证接近范围，不必先完全对准。
                # 未达到夹持精度前，先降到物块上方净空，不能直接穿入物块。
                floor = self.target_z if stable else self.target_z + self.limits.approach_clearance
                candidate_z = max(floor, z - self.limits.descent_rate * dt)
                candidate_z = min(z, candidate_z)
                corridor = self.adapter.corridor_clear(feedback, current, candidate_z)
                if error <= self.limits.approach_error and corridor:
                    self.phase = Phase.DESCEND
                    z = candidate_z
                else:
                    # 覆盖旧的下降目标；禁止让上一条下降指令继续执行。
                    self.adapter.hold()
                    self.stable_since = None
                    if not self.adapter.corridor_clear(feedback, current, z):
                        return self.phase
            elif not (aligned and matched):
                self.abort('闭爪期间失配')
                return self.phase
            if not self.adapter.reachable(current, z) or not self.adapter.reachable(future, self.target_z):
                self.abort('预测目标超出可达范围')
                return self.phase
            # 目标只活到原始观测/反馈期限，循环处理旧帧不能延长有效期。
            expires = min(self.tracker.stamp, feedback['stamp']) + self.limits.max_frame_age
            self.adapter.track(current, z, self.tracker.velocity.copy(), expires)
            if self.phase == Phase.DESCEND and stable and abs(feedback['z'] - self.target_z) <= self.limits.height_tolerance:
                self.close_started = now
                self._issue(Phase.CLOSE, now, self.adapter.close)
            elif self.phase == Phase.CLOSE and now - self.close_started >= self.limits.close_seconds and self._completed(feedback):
                self._issue(Phase.LIFT, now, self.adapter.raise_clear,
                            self.target_z + self.limits.lift_clearance)
        elif self.phase == Phase.LIFT:
            if self._completed(feedback) and abs(feedback['z'] - (self.target_z + self.limits.lift_clearance)) <= self.limits.height_tolerance:
                self._issue(Phase.TRANSFER, now, self.adapter.transfer, self.adapter.transfer_pose)
        elif self.phase == Phase.TRANSFER and self._completed(feedback):
            self._issue(Phase.RELEASE, now, self.adapter.release)
        elif self.phase == Phase.RELEASE and self._completed(feedback):
            self.phase = Phase.DONE
        return self.phase
