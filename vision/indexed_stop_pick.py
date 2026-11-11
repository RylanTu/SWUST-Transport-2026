"""三停位主动遍历与停留抓取。输入是曝光姿态反解后的基座坐标，不是像素。

在整张转盘内找新图中的抓取点。名义停位用于观察姿态和顺时针遍历，
不能替代颜色识别或停稳验收。所有速度/误差门限是待实车验证的初值。
"""
from collections import deque
import math
import numpy as np
from dynamic_grasp import pixel_to_base

VISUAL_P_GAIN = .35
VISUAL_FAR_P_GAIN = .55  # 远离中心加快追近；进入12mm内逐渐恢复低增益。
TARGET_FILTER_TAU_SECONDS = .1
LOCAL_REACQUIRE_SECONDS = .8
CENTER_LOCAL_REACQUIRE_WITH_CANDIDATES_SECONDS = 1.3
LOCAL_REACQUIRE_RADIUS_MM = 15.
CENTER_DROPOUT_COAST_SECONDS = .22
MIN_STOP_SAMPLES = 4
PUSH_HOLD_MM = .6
PUSH_LIMIT_ARRIVAL_MM = .5
ALIGNED_DESCENT_STEP_MM = 7.
CLOSE_HEIGHT_TOLERANCE_MM = .5
DIRECT_DESCENT_STEP_MM = 10.
DIRECT_ASSOCIATION_MM = 12.
DIRECT_PREDICTION_SECONDS = .30
DIRECT_TRACK_LOSS_SECONDS = .50
TRAVEL_LIFT_TOLERANCE_MM = .25

DISK_RADIUS_MM = 150.  # 规则图2：盘直径300mm，区别于物块轨道直径200mm。


def rule_stop_centers(layout):
    """规则图2：物块圆周直径200mm，120度均布。坐标为机械臂基座XY。

    center_xy_mm来自停车位置+回转中心偏置，不能单靠规则确定。
    near_direction_deg为盘心指向靠车物块的角度；不是舵机PWM角。
    nominal点只用于观察搜索，不直接当作最终夹持点。
    """
    center=np.asarray(layout['center_xy_mm'],float)
    phase=float(layout.get('near_direction_deg',180))
    if center.shape!=(2,) or not np.isfinite(center).all() or not math.isfinite(phase):
        raise ValueError('RULE DISK POSITION INVALID')
    angles=np.radians(phase+np.arange(3)*120)
    return center+100*np.column_stack((np.cos(angles),np.sin(angles)))


class IndexedStopPick:
    def __init__(self, config, geometry, limits, calibration_trial=False):
        nominal=bool(config and config.get('rule_layout') is not None)
        if not config or (nominal and not calibration_trial) or (not nominal and config.get('validated') is not True):
            raise ValueError('INDEXED STOPS NEED CAL')
        self.g, self.l = geometry, limits
        self.direct_grasp = config.get('direct_grasp') is True
        self.center_only = config.get('center_only') is True
        self.center_hint = None
        self.center_hint_stamp = None
        self.center_probes = []
        self.center_probe_goal = None
        self.center_probe_deadline = None
        self.circular_search = config.get('circular_search') is True
        self.scan_angle = None
        self.scan_stamp = None
        self.centers = (rule_stop_centers(config['rule_layout']) if nominal
                        else np.asarray(config['centers_xy_mm'], float))
        if self.centers.shape != (3, 2) or not np.isfinite(self.centers).all():
            raise ValueError('INDEXED THREE CENTERS')
        if nominal:
            self.disk_center = np.asarray(config['rule_layout']['center_xy_mm'], float)
        else:
            # 兼容只保存三个停位的旧标定，用它们反求物块轨道和转盘的共同圆心。
            a = 2*(self.centers[1:]-self.centers[0])
            b = (self.centers[1:]**2).sum(axis=1)-(self.centers[0]**2).sum()
            try:
                self.disk_center = np.linalg.solve(a,b)
            except np.linalg.LinAlgError as exc:
                raise ValueError('INDEXED DISK CENTER') from exc
        self.disk_window = self.disk_center, DISK_RADIUS_MM
        self.safe = float(config.get('safe_lift_mm', 0))
        self.descent_by_stop = config.get('descent_by_stop_mm', {})
        lift_max = geometry.c['validated_joint_box'][1][1]
        if (not isinstance(self.descent_by_stop, dict) or any(
                stop not in ('0', '1', '2') or type(depth) not in (float, int)
                or not self.safe < depth <= lift_max
                for stop, depth in self.descent_by_stop.items())):
            raise ValueError('INDEXED STOP DESCENT')
        self.observe_time = float(config.get('observe_seconds', .20))
        self.stop_time = float(config.get('stop_seconds', .16))
        self.stop_spread = float(config.get('stop_spread_mm', 1.5))
        self.stop_speed = float(config.get('stop_speed_mm_s', 6))
        self.restart = float(config.get('restart_mm', 2.5))
        values = [self.safe, self.observe_time, self.stop_time,
                  self.stop_spread, self.stop_speed, self.restart]
        if not np.isfinite(values).all() or self.safe < 0 or min(values[1:]) <= 0:
            raise ValueError('INDEXED PARAMETERS')
        # 基座XY为右手系，按负极角排序即从上方看顺时针；不依赖相机左右。
        center = self.disk_center
        self.order = list(np.argsort(-np.arctan2(self.centers[:,1]-center[1], self.centers[:,0]-center[0])))
        self.observers = []
        for point in self.centers:
            q = geometry.inverse(point, geometry.c['home_grip_z_mm']-self.safe, geometry.c['yaw_zero_deg'])
            if not geometry.corridor(q, q):
                raise ValueError('INDEXED OBSERVER OUTSIDE CALIBRATED BOX')
            self.observers.append(q)
        self.index = self.order[0]
        self.arrived = None
        self.samples = deque()
        self.last_stamp = None
        self.anchor = None
        self.direct_grasp_z = None
        self.aligned_joints = None
        self.requested_push_mm = None
        self.last_tracking_push = None
        self.last_tracking_goal = None
        self.tracking_point = None
        self.tracking_stamp = None
        self.tracking_omega = 0.
        self.filtered_point = None
        self.locked = None
        self.recovering = False
        self.phase = 'scan'
        self.reacquire_started = None
        self.reacquire_reference = None
        self.reacquire_candidate = None
        self.reacquire_candidate_stamp = None
        self.missing_hold_pose = None
        self.center_loss_stopped = False
        self.next_stop = None
        self.next_deadline = None
        # 实测顺时针120度移动4秒、停4秒；只是搜索等待预算，不是停稳证明。
        self.move_seconds = float(config.get('move_seconds', 4.0))
        self.dwell_seconds = float(config.get('dwell_seconds', 4.0))
        if not np.isfinite([self.move_seconds,self.dwell_seconds]).all() or min(self.move_seconds,self.dwell_seconds)<=0:
            raise ValueError('INDEXED DISK TIMING')
        # 兼容旧标定文件的4秒等待值，避免目标刚到就退出下一站观察。
        self.next_wait = max(float(config.get('next_stop_wait_seconds',8.0)),
                             self.move_seconds+self.dwell_seconds)
        if not math.isfinite(self.next_wait) or self.next_wait<=0:
            raise ValueError('INDEXED NEXT WAIT')
        self.visited = set()
        # 三停位位于同一圆周，使用外接圆心而非不等间距点的均值。
        self.overview_pending = bool(config.get('overview_enabled', True))
        self.overview_started = None
        self.overview_colors = {}
        self.overview_reason = ''
        self.overview_pose = None
        try:
            disk_center = self.disk_center
            q = geometry.inverse(disk_center, geometry.c['home_grip_z_mm']-self.safe,
                                 geometry.c['yaw_zero_deg'])
            # 相机固定在夹爪上：同时补偿安装平移和倾角，使画面中心朝向盘中心。
            top_z=float(np.mean([m['top_z_mm'] for m in geometry.c['materials'].values()]))
            width,height=geometry.c['image_size']
            for _ in range(8):
                sight=pixel_to_base((width/2,height/2),geometry.k,geometry.camera(q),top_z)[:2]
                offset = sight-geometry.tool(q)[:2,3]
                q = geometry.inverse(disk_center-offset, geometry.c['home_grip_z_mm']-self.safe,q[2])
            if not geometry.corridor(q,q): raise ValueError('outside box')
            self.overview_pose = q
        except (ValueError, np.linalg.LinAlgError):
            self.overview_pending = False
            self.overview_reason = 'center_unreachable'
        if self.center_only and not self.overview_pending:
            raise ValueError('CENTER SEARCH NEEDS REACHABLE OVERVIEW')

    def overview_step(self, pose, stamp, points, color_points, overview_hint=None):
        """总览只选下一观察位，不把高位一帧识别当作停稳/闭爪证据。"""
        if pose[1] > self.safe+self.l.height_tolerance:
            goal=pose.copy();goal[1]=self.safe
            self.phase='overview_raise'
            return 1,self.bounded(pose,goal)
        goal=self.overview_pose
        if np.max(np.abs(goal-pose)/[2.,1.,.8])>1:
            self.phase='overview_move'
            return 1,self.bounded(pose,goal)
        if self.overview_started is None: self.overview_started=stamp
        self.phase='overview_observe'
        self.overview_colors = {str(c): [np.asarray(p).tolist() for p in rows]
                                for c,rows in (color_points or {}).items()}
        candidates = self.on_disk(points)
        if len(candidates)==1:
            self.index = self.nearest_stop(candidates[0])
            self.overview_reason='target_found'
            if self.center_only or self.circular_search:
                self.overview_pending=False
                self.reset_observation()
                if self.center_only:
                    # 将实测圆心交给跟踪，单帧漏检先在当前位置重找。
                    z = self.g.c['home_grip_z_mm'] - self.safe
                    goal = self.limit_push(self.g.inverse(candidates[0],z,pose[2]))
                    if not self.g.corridor(pose,goal):
                        self.overview_pending = True
                        self.overview_reason = 'target_unreachable'
                        return 1,pose.copy()
                    self.locked = self.index
                    self.tracking_point = candidates[0].copy()
                    self.tracking_stamp = stamp
                    self.phase = 'overview_target'
                    if self.full_travel and abs(pose[1]-self.safe)<=TRAVEL_LIFT_TOLERANCE_MM:
                        return 7,goal
                    return 1,self.bounded(pose,goal)
                self.phase='overview_target'
                goal=self.visual_goal(pose,candidates[0],self.g.c['home_grip_z_mm']-self.safe)
                return 1,self.bounded(pose,goal)
        elif self.center_only:
            previous, previous_stamp = self.center_hint, self.center_hint_stamp
            self.center_hint, self.center_hint_stamp = overview_hint, stamp
            if (overview_hint is not None and previous is not None and
                    0 < stamp-previous_stamp <= self.l.max_frame_age and
                    np.linalg.norm(overview_hint-previous)<=20 and
                    all(np.linalg.norm(overview_hint-p)>30 for p in self.center_probes)):
                z = self.g.c['home_grip_z_mm'] - self.safe
                approach = self.limit_push(self.g.inverse(overview_hint,z,pose[2]))
                if self.g.corridor(pose,approach):
                    self.center_probes.append(overview_hint.copy())
                    self.center_probe_goal = approach
                    self.center_probe_deadline = stamp+1.3
                    self.overview_pending = False
                    self.phase = 'center_probe'
                    if self.full_travel and abs(pose[1]-self.safe)<=TRAVEL_LIFT_TOLERANCE_MM:
                        return 7,approach
                    return 1,self.bounded(pose,approach)
            return 1,pose.copy()
        elif stamp-self.overview_started < self.observe_time:
            return 1,pose.copy()
        else:
            self.overview_reason='partial_or_empty_fov'
        self.overview_pending=False
        self.reset_observation()
        self.arrived=None
        self.phase='overview_to_stop'
        if self.circular_search:
            return self.circle_search(pose,stamp)
        return 1,self.bounded(pose,self.observers[self.index])

    def circle_search(self, pose, stamp):
        """沿盘心周围100mm物块轨道慢扫，使用新帧时间推进，卡帧不跳远。

        每帧先检测再推进，目标出现立即进入真实圆心跟踪。
        相机随机构运动，通过相机外参补偿视轴偏移。
        """
        if self.scan_angle is None:
            relative=self.g.tool(pose)[:2,3]-self.disk_center
            self.scan_angle=math.atan2(relative[1],relative[0]) if np.linalg.norm(relative)>10 else math.pi
        dt=0 if self.scan_stamp is None else np.clip(stamp-self.scan_stamp,0,.1)
        self.scan_stamp=stamp
        self.scan_angle-=math.radians(20)*dt
        point=self.disk_center+100*np.array([math.cos(self.scan_angle),math.sin(self.scan_angle)])
        z=self.g.c['home_grip_z_mm']-self.safe
        goal=self.g.inverse(point,z,pose[2])
        top_z=float(np.mean([m['top_z_mm'] for m in self.g.c['materials'].values()]))
        width,height=self.g.c['image_size']
        for _ in range(4):
            sight=pixel_to_base((width/2,height/2),self.g.k,self.g.camera(goal),top_z)[:2]
            goal=self.g.inverse(point-(sight-self.g.tool(goal)[:2,3]),z,goal[2])
        self.phase='circle_search'
        goal=self.limit_push(goal)
        if not self.g.corridor(pose,goal):
            return 1,pose.copy()
        return 1,self.bounded(pose,goal)

    def reset_observation(self):
        self.samples.clear()
        self.anchor = None
        self.direct_grasp_z = None
        self.aligned_joints = None
        self.last_tracking_push = None
        self.last_tracking_goal = None
        self.tracking_point = None
        self.tracking_stamp = None
        self.tracking_omega = 0.
        self.filtered_point = None

    def next_index(self, current):
        return self.order[(self.order.index(int(current))+1)%3]

    def on_disk(self, points):
        """校验基座坐标和实体盘边，不用物块与名义停位的距离过滤。"""
        return [p for p in (np.asarray(xy, float) for xy in points)
                if p.shape == (2,) and np.isfinite(p).all()
                and np.linalg.norm(p-self.disk_center) <= DISK_RADIUS_MM]

    def predicted_tracking_point(self, stamp):
        """用连续观测确认的圆周运动补偿延迟。"""
        if self.tracking_point is None or self.tracking_stamp is None:
            return None
        dt = np.clip(stamp-self.tracking_stamp, 0., DIRECT_PREDICTION_SECONDS)
        angle = self.tracking_omega*dt
        c, s = math.cos(angle), math.sin(angle)
        x, y = self.tracking_point-self.disk_center
        return self.disk_center + [c*x-s*y,s*x+c*y]

    def direct_tracking_lost(self, now):
        return (self.center_only and self.direct_descent_active and
                self.tracking_stamp is not None and now-self.tracking_stamp > DIRECT_TRACK_LOSS_SECONDS)

    def nearest_stop(self, point):
        return int(np.argmin(np.linalg.norm(self.centers-point,axis=1)))

    def limit_push(self, goal):
        """视觉目标可以超出前推行程，只限制执行量，不移动识别圆心。

        保留升降、回转的原有限位；闭爪仍使用真实圆心误差，不能把
        限幅后的机械端点当作物块位置而误报对中。
        """
        goal = np.asarray(goal, float).copy()
        low, high = self.g.c['validated_joint_box'][0]
        goal[0] = np.clip(goal[0], low, high)
        return goal

    def execution_pose(self, pose):
        """只对规划起点吸收边界附近的反馈超差，不放宽命令限位。

        前推/升降编码器的越界值由遥测记录，规划和下发指令使用限幅后的起点。
        回转与真实图像位置仍使用原值。
        """
        pose = np.asarray(pose, float).copy()
        bounds = np.asarray(self.g.c['validated_joint_box'],float)
        pose[:2] = np.clip(pose[:2],bounds[:2,0],bounds[:2,1])
        return pose

    def begin_reacquire(self, stamp):
        # 丢失后先在当前位置找，不退回名义观察位。0.8s为调试初值。
        if self.reacquire_started is None:
            self.reacquire_started = stamp
            self.reacquire_reference = self.tracking_point

    def end_reacquire(self):
        self.reacquire_started = None
        self.reacquire_reference = None
        self.reacquire_candidate = None
        self.reacquire_candidate_stamp = None
        self.missing_hold_pose = None
        self.center_loss_stopped = False

    def confirm_local_candidate(self, candidates, stamp):
        """局部重锁只用于高位；两次新鲜观测一致才恢复跟随。"""
        self.begin_reacquire(stamp)
        reference = self.reacquire_reference
        center = self.centers[self.index] if reference is None else reference
        nearby = [(float(np.linalg.norm(p-center)),p) for p in candidates
                  if reference is not None or self.nearest_stop(p) == self.index]
        if reference is not None:
            nearby = [(distance,p) for distance,p in nearby if distance <= LOCAL_REACQUIRE_RADIUS_MM]
            if not nearby and len(candidates) == 1:
                nearby = [(0.,candidates[0])]  # 画面里只有一个目标色候选时，也须连续确认。
        previous = self.reacquire_candidate
        previous_stamp = self.reacquire_candidate_stamp
        if previous is not None and 0 < stamp-previous_stamp <= self.l.max_frame_age:
            tolerance = self.restart
            if self.center_only:
                # 顺时针每次转120度，允许相邻曝光间的正常盘面位移。
                motion = 100 * math.radians(120) / self.move_seconds * (stamp-previous_stamp)
                tolerance = min(DIRECT_ASSOCIATION_MM, self.restart+motion)
            matches = [p for _,p in nearby if np.linalg.norm(p-previous) <= tolerance]
            if len(matches) == 1:
                return matches[0]
        nearby.sort(key=lambda row: row[0])
        self.reacquire_candidate = None
        if nearby and (len(nearby) == 1 or nearby[1][0]-nearby[0][0] > self.restart):
            self.reacquire_candidate = nearby[0][1].copy()
            self.reacquire_candidate_stamp = stamp
        return None

    def at_travel_height(self, pose):
        return abs(pose[1]-self.safe) <= min(TRAVEL_LIFT_TOLERANCE_MM, self.l.height_tolerance)

    def must_raise_before_search(self, pose):
        # 上一条下降命令可能尚未出现在反馈里，先由固件取消并抬升再换位。
        return not self.at_travel_height(pose) or self.phase in ('track_approach', 'align_descend','track_gap_hold')

    def visual_goal(self, pose, point, z, moving=False):
        """仅精对中使用P增量；搜索行程仍用原速度，无积分累积。

        目标滤波只用于控制，停稳/闭爪继续按未滤波观测验收。
        近中心保留0.35，误差12～30mm之间连续增至0.55；需实车验证。
        """
        tool = self.g.tool(pose)[:2,3]
        error = np.asarray(point, float)-tool
        distance = float(np.linalg.norm(error))
        # 死区取夹取容差的一半，给原始观测验收留余量。
        # 死区外连续增加修正量，避免跨边界时突然启停；不累积积分。
        deadband = self.l.capture_error*.5
        scale = max(0., 1.-deadband/distance) if distance > 0. else 0.
        far = np.clip((distance-12.)/18., 0., 1.)
        gain = VISUAL_P_GAIN + (VISUAL_FAR_P_GAIN-VISUAL_P_GAIN)*far
        if moving:
            gain = max(gain,.75)
        xy = tool + gain*scale*error
        return self.g.inverse(xy,z,pose[2])

    def bounded(self, pose, goal, lift_step_mm=4.):
        pose = self.execution_pose(pose)
        goal = self.limit_push(goal)
        if not self.g.corridor(pose, goal):
            raise ValueError('INDEXED MOTION LIMIT')
        delta = goal-pose
        # 全轴共享步长比例，不逐轴裁剪改变移动方向。
        scale = max(1., float(np.max(np.abs(delta)/[20.,lift_step_mm,8.])))
        return pose+delta/scale

    def tracking_goal(self, pose, target, point, lift_step_mm=4., hold_limits=(20.,8.)):
        """对前推/回转保持绝对目标；不能拿滞后反馈反复重建更近的P目标。

        真实目标越过旧指令时立即允许反向，避免将正常跟踪误当作抖动。
        升降不参加保持，下降一旦启动仍持续执行。
        """
        goal = self.bounded(pose, target, lift_step_mm=lift_step_mm)
        push = self.last_tracking_push
        tolerance = min(PUSH_HOLD_MM, self.l.capture_error/(3*self.g.push_scale))
        if push is not None and abs(push-pose[0]) <= hold_limits[0]:
            measured_push = self.g.inverse(point, self.g.c['home_grip_z_mm'], pose[2])[0]
            if abs(measured_push-push) <= tolerance and abs(target[0]-push) <= tolerance:
                held = goal.copy()
                held[0] = push
                if self.g.corridor(pose, held):
                    goal = held
        previous = self.last_tracking_goal
        if previous is not None:
            raw_goal = self.limit_push(self.g.inverse(point,self.g.c['home_grip_z_mm'],pose[2]))
            radius = np.linalg.norm(self.g.tool(pose)[:2,3])
            yaw_tolerance = np.degrees(tolerance*self.g.push_scale/max(radius,1.))
            held = goal.copy()
            for axis, band, max_delta in ((0,tolerance,hold_limits[0]),(2,yaw_tolerance,hold_limits[1])):
                outstanding = previous[axis]-pose[axis]
                if abs(outstanding)>max_delta:
                    continue
                quiet = abs(raw_goal[axis]-previous[axis])<=band and abs(goal[axis]-previous[axis])<=band
                # 驱动器未走完时，P项相对旧反馈缩小目标，不能让轴倒回去。
                same_direction = (abs(outstanding)>band
                                  and (raw_goal[axis]-previous[axis])*np.sign(outstanding)>=-band
                                  and (goal[axis]-previous[axis])*np.sign(outstanding)<0)
                if quiet or same_direction:
                    held[axis] = previous[axis]
            if self.g.corridor(pose,held):
                goal = held
        self.last_tracking_push = goal[0]
        self.last_tracking_goal = goal.copy()
        return goal

    def travel_step(self, pose, closing=False):
        """高位到观察位只依赖新鲜轴反馈，不等待途中精识别。

        名义停位只用于空载搜索；到位后仍须新图确认颜色、位置和停稳，
        不能用该分支下降、闭爪或报告抓取成功。
        """
        if (self.center_only or self.circular_search) and not self.overview_pending:
            return None  # 离开总览后持续读图，不前往名义停位。
        if closing or self.anchor is not None or self.locked is not None or self.recovering or self.reacquire_started is not None:
            return None
        pose = self.execution_pose(pose)
        if not self.at_travel_height(pose):
            return None
        goal = self.overview_pose if self.overview_pending else self.observers[self.index]
        if np.max(np.abs(goal-pose)/[2.,1.,.8]) <= 1:
            return None
        self.reset_observation()
        self.arrived = None
        self.phase = 'overview_move' if self.overview_pending else 'move_observer'
        if self.full_travel:
            goal = self.limit_push(goal)
            if not self.g.corridor(pose, goal):
                raise ValueError('INDEXED MOTION LIMIT')
            # 固件V7在高位独立执行整段并去重，低位跟踪仍保留小步限幅。
            return 7, goal.copy()
        return 1, self.bounded(pose, goal)

    full_travel = False

    @property
    def direct_descent_active(self):
        return self.direct_grasp and self.direct_grasp_z is not None

    full_descent = False  # 仅主控明确通告V6后允许一次下发全行程。

    def direct_height_goal(self, feedback_pose):
        if not self.direct_descent_active:
            return None
        depth = self.g.c['home_grip_z_mm'] - self.direct_grasp_z
        if abs(feedback_pose[1]-depth) > min(self.l.height_tolerance,CLOSE_HEIGHT_TOLERANCE_MM):
            return None
        pose = self.execution_pose(feedback_pose)
        goal = pose.copy()
        goal[1] = depth
        return self.bounded(pose, goal)

    def continue_direct_descent(self, pose, last_goal):
        # 缺图时沿用最后一次下发的水平目标，只推进已确认的下降行程。
        # 升降继续使用主控支持的短步长，不靠旧图发闭爪指令。
        pose = self.execution_pose(pose)
        goal = last_goal.copy() if last_goal is not None else pose.copy()
        goal[1] = self.g.c['home_grip_z_mm'] - self.direct_grasp_z
        step = max(DIRECT_DESCENT_STEP_MM, goal[1]-pose[1]) if self.full_descent else DIRECT_DESCENT_STEP_MM
        return self.bounded(pose, goal, lift_step_mm=step)

    def hold_direct_descent(self):
        self.phase = 'track_gap_hold'
        self.requested_push_mm = None

    def retreat(self, pose):
        self.recovering = True
        self.end_reacquire()
        self.reset_observation()
        goal = pose.copy(); goal[1] = self.safe
        self.phase = 'raise_research'
        # 恢复仅沿升降轴回最高位，一次给完整目标；固件负责去重。
        return 5, self.bounded(pose, goal, lift_step_mm=max(4., abs(goal[1]-pose[1])))

    def step(self, pose, stamp, points, now, material, closing=False, complete=False, color_points=None,
             overview_hint=None, coast_on_loss=False):
        feedback_pose = np.asarray(pose,float)
        pose = self.execution_pose(pose)
        self.requested_push_mm = None
        if stamp == self.last_stamp:
            return None  # 重复帧不能增加停稳证据或完成闭爪。
        if now-stamp > self.l.max_frame_age or now < stamp:
            if self.direct_descent_active:
                return self.hold_direct_descent()
            return self.retreat(pose)
        if self.last_stamp is not None and (stamp <= self.last_stamp or stamp-self.last_stamp > self.l.max_frame_age):
            if self.direct_descent_active:
                if stamp < self.last_stamp:
                    return self.hold_direct_descent()
                # 新图恢复后重置滤波，但保留最后匹配的圆心和锁定高度。
                self.samples.clear()
                self.filtered_point = None
            elif (stamp < self.last_stamp or not (self.center_only and self.direct_grasp)
                  or self.tracking_stamp is None or stamp-self.tracking_stamp > DIRECT_TRACK_LOSS_SECONDS):
                self.reset_observation()
        self.last_stamp = stamp
        if self.overview_pending and not closing:
            return self.overview_step(pose,stamp,points,color_points,overview_hint)
        if self.recovering:
            if not self.at_travel_height(pose):
                return self.retreat(pose)
            self.recovering = False
            if self.next_stop is not None:
                self.index = self.next_stop
            elif self.locked is not None:
                self.index = self.locked  # 单次丢图或同停位偏移，先在当前停位重新找。
            self.locked = None; self.arrived = None
        candidates = []
        for point in self.on_disk(points):
            grasp = self.g.inverse(point, material['grasp_z_mm'], pose[2])
            if self.g.corridor(pose, self.limit_push(grasp)):
                candidates.append(point)
        if self.center_probe_goal is not None:
            if len(candidates)!=1 and stamp<self.center_probe_deadline:
                # 方向提示只能移动高位，等精定位给出唯一圆心后才进入跟踪。
                self.phase = 'center_probe'
                if self.full_travel and abs(pose[1]-self.safe)<=TRAVEL_LIFT_TOLERANCE_MM:
                    return 7,self.center_probe_goal
                return 1,self.bounded(pose,self.center_probe_goal)
            self.center_probe_goal = None
            self.center_probe_deadline = None
        if self.next_stop is not None:
            goal=self.observers[self.next_stop]
            if np.max(np.abs(goal-pose)/[2.,1.,.8])>1:
                if self.must_raise_before_search(pose):
                    return self.retreat(pose)
                self.phase='move_next_stop'
                return 1,self.bounded(pose,goal)
            self.visited.add(int(self.next_stop))
            if self.next_deadline is None:self.next_deadline=stamp+self.next_wait
            if stamp>=self.next_deadline:
                # 漏看一次转动或推断失效时才恢复遍历，不能无限等在空位置。
                self.next_stop=None;self.next_deadline=None;self.reset_observation()
            else:
                # 移向顺时针下一站时排除仍在上一站的旧目标。整个扇区都可接收。
                candidates = [p for p in candidates if self.nearest_stop(p) == self.next_stop]
                if not candidates:
                    self.phase='wait_next_stop'
                    return 1,self.bounded(pose,goal)
        point = candidates[0] if len(candidates)==1 else None
        moving_follow = self.direct_grasp and self.center_only
        reference = self.tracking_point if self.direct_grasp or self.anchor is None else self.anchor
        if moving_follow:
            reference = self.predicted_tracking_point(stamp)
        if reference is not None:
            # 停稳前也关联上次真实圆心，额外边缘不再触发返回观察位。
            nearest = min(candidates, key=lambda p: np.linalg.norm(p-reference)) if candidates else None
            association = DIRECT_ASSOCIATION_MM if self.direct_grasp else self.restart
            if moving_follow and self.tracking_stamp is not None:
                dt = min(DIRECT_PREDICTION_SECONDS, max(0., stamp-self.tracking_stamp))
                association += 100.*math.radians(120.)/self.move_seconds*dt
            if nearest is not None and np.linalg.norm(nearest-reference) <= association:
                point = nearest
            elif self.direct_grasp or self.anchor is None:
                point = None  # 尚未停稳时不立即跳到另一个孤立候选。
        if (not self.direct_grasp and self.anchor is not None and point is not None
                and np.linalg.norm(point-self.anchor) > self.restart):
            if closing or self.must_raise_before_search(pose):
                return self.retreat(pose)
            self.begin_reacquire(stamp)
            self.reset_observation()
            point = None  # 单帧跳变先重新确认，不能据此认定转盘已经换位。
        if (self.anchor is None and not closing and not self.must_raise_before_search(pose)
                and (point is None or (self.reacquire_started is not None and reference is None))
                and (candidates or self.reacquire_started is not None)):
            point = self.confirm_local_candidate(candidates, stamp)
            if point is not None:
                self.reset_observation()  # 新锁定的点独立累积停稳证据。
        if point is None:
            if self.direct_descent_active:
                if closing:
                    # 主控已接受闭爪。夹指遮住顶面时保持高度，等本次闭合完成。
                    return self.hold_direct_descent()
                if self.direct_tracking_lost(now):
                    return self.retreat(pose)
                return self.hold_direct_descent()
            if closing or self.must_raise_before_search(pose):
                if ((not candidates or self.direct_grasp) and self.anchor is not None and self.tracking_stamp is not None
                        and 0 <= now-self.tracking_stamp <= self.l.max_frame_age):
                    self.phase = 'track_gap_hold'
                    return 1,pose.copy()  # 漏一帧停在当前高度，等待新图，不续期跟踪证据。
                return self.retreat(pose)
            if self.locked is not None or self.reacquire_started is not None:
                self.begin_reacquire(stamp)
                self.samples.clear()
                self.anchor = None
                self.aligned_joints = None
                # 短时漏检不清除尚未执行完的绝对目标，避免恢复时重建更近的目标。
                if not moving_follow:
                    self.last_tracking_push = None
                    self.last_tracking_goal = None
                if not moving_follow and self.tracking_stamp is not None and stamp-self.tracking_stamp > self.observe_time:
                    self.tracking_point = None  # 原地扩大重识别，不继续追旧圆心。
                    self.filtered_point = None
                local_wait = (CENTER_LOCAL_REACQUIRE_WITH_CANDIDATES_SECONDS
                              if moving_follow and candidates
                              else LOCAL_REACQUIRE_SECONDS)
                if stamp-self.reacquire_started < local_wait:
                    self.phase = 'target_missing_hold'
                    if self.center_only:
                        if coast_on_loss:
                            return None  # 总览转场仍有效，由服务续发同一个高位目标。
                        # 短漏检让上一个有限目标走完。持续漏检时停轴一次，
                        # 不把滞后的编码器位置下发为新的绝对目标。
                        if (moving_follow and self.tracking_omega < 0 and self.tracking_stamp is not None
                                and stamp-self.tracking_stamp <= DIRECT_PREDICTION_SECONDS):
                            aim = self.predicted_tracking_point(now)
                            goal = self.limit_push(self.g.inverse(aim,self.g.c['home_grip_z_mm']-self.safe,pose[2]))
                            if self.g.corridor(pose,goal):
                                return 1,self.tracking_goal(pose,goal,aim)
                        if (stamp-self.reacquire_started < CENTER_DROPOUT_COAST_SECONDS or
                                self.center_loss_stopped):
                            return None
                        self.center_loss_stopped = True
                        # 主控已停止，之前的绝对目标不再代表仍在执行的动作。
                        self.last_tracking_push = None
                        self.last_tracking_goal = None
                        return 0,pose.copy()
                    if self.missing_hold_pose is None:
                        self.missing_hold_pose = pose.copy()
                    return 1,self.bounded(pose,self.missing_hold_pose)
                if not self.center_only:
                    self.index = self.next_index(self.index)
                self.end_reacquire()
            self.reset_observation()
            self.locked = None
            if self.center_only:
                self.overview_pending = True
                self.overview_started = None
                self.next_stop = self.next_deadline = None
                return self.overview_step(pose,stamp,[],None)
            if self.circular_search:
                self.next_stop=None
                return self.circle_search(pose,stamp)
            goal = self.observers[self.index]
            if np.max(np.abs(goal-pose)/[2.,1.,.8]) <= 1:
                self.visited.add(int(self.index))
                if self.arrived is None: self.arrived = stamp
                elif stamp-self.arrived >= self.observe_time:
                    self.index = self.next_index(self.index); self.arrived = None
                    goal = self.observers[self.index]
            else: self.arrived = None
            self.phase = 'scan'
            return 1, self.bounded(pose, goal)
        slot = self.nearest_stop(point)
        if self.circular_search:
            self.scan_angle=None
            self.scan_stamp=None
        if not self.direct_grasp and self.anchor is not None and np.linalg.norm(point-self.anchor) <= self.restart:
            slot = self.locked  # 锁定后围绕真实圆心关联，跨名义扇区边界也不重置。
        if not self.direct_grasp and self.locked is not None and slot != self.locked:
            if closing or self.must_raise_before_search(pose):
                return self.retreat(pose)
            self.reset_observation()
        self.locked = slot; self.index = slot; self.arrived = None
        # 一旦在下一站接到目标，退出走观察位分支，避免对中稍微伸出就被拉回去。
        self.next_stop = None; self.next_deadline = None
        self.end_reacquire()
        # 时间常数0.1s，基座坐标滤波，不对随相机移动的像素直接取平均。
        dt = stamp-self.tracking_stamp if self.tracking_stamp is not None else 0.
        if self.filtered_point is None or dt <= 0:
            self.filtered_point = point.copy()
        else:
            alpha = 1.-math.exp(-dt/TARGET_FILTER_TAU_SECONDS)
            self.filtered_point += alpha*(point-self.filtered_point)
        if moving_follow:
            self.tracking_omega = self.confirmed_tracking_omega(stamp, point)
        self.tracking_point = point.copy()
        self.tracking_stamp = stamp
        self.samples.append((stamp,point.copy()))
        # 同时保留最少帧数和最短观察时长。帧率较低时，四帧自然跨过160ms。
        while len(self.samples) > MIN_STOP_SAMPLES and stamp-self.samples[1][0] >= self.stop_time:
            self.samples.popleft()
        if self.direct_grasp:
            aim = self.predicted_tracking_point(now) if moving_follow else point
            return self.direct_step(pose,feedback_pose,point,material['grasp_z_mm'],closing,complete,aim)
        stable = False
        if len(self.samples)>=MIN_STOP_SAMPLES and stamp-self.samples[0][0]>=self.stop_time:
            ts=np.array([r[0] for r in self.samples]); xy=np.array([r[1] for r in self.samples])
            ts-=ts.mean()
            speed=np.linalg.norm((ts[:,None]*(xy-xy.mean(axis=0))).sum(axis=0)/(ts@ts))
            stable = np.max(np.linalg.norm(xy-xy.mean(axis=0),axis=1))<=self.stop_spread and speed<=self.stop_speed
        # 停稳建立后以固定锚点监测重启，避免下降透视/边缘噪声使速度门限反复抖动。
        # 锚点不随帧移动，因此缓慢累计漂移也不能无限续期停稳状态。
        stable = stable or self.anchor is not None
        tool = self.g.tool(feedback_pose)[:3,3]  # 对中和夹取验收仍使用真实反馈。
        grasp_z = material['grasp_z_mm']
        if not stable:
            # 减速且已接近时先边追边降到净空高度，停稳窗口继续在后台积累。
            # 下到实际夹取高度仍由后面的停稳和对中条件控制。
            clearance_z = min(self.g.c['home_grip_z_mm']-self.safe,
                              grasp_z+self.l.approach_clearance)
            approach_error = min(self.l.approach_error, 3*self.l.capture_error)
            near = np.linalg.norm(point-tool[:2]) <= approach_error
            recent = list(self.samples)[-3:]
            slow = len(recent) == 3 and all(
                0 < t1-t0 <= self.l.max_frame_age and np.linalg.norm(p1-p0) <= self.stop_speed*(t1-t0)
                for (t0,p0),(t1,p1) in zip(recent,recent[1:]))
            if closing or (not (near and slow) and self.must_raise_before_search(pose)):
                return self.retreat(pose)
            self.phase = 'track_approach' if near and slow else 'observe_stop'
            z = clearance_z if near and slow else self.g.c['home_grip_z_mm']-self.safe
            target = self.visual_goal(pose,self.filtered_point,z)
            return 1, self.tracking_goal(pose,target,point)
        mean = np.mean([r[1] for r in self.samples],axis=0)
        if self.anchor is None: self.anchor=mean.copy()
        requested = self.g.inverse(mean,grasp_z,pose[2])
        reachable = self.limit_push(requested)
        at_push_limit = requested[0] != reachable[0]
        if at_push_limit:
            self.requested_push_mm = float(requested[0])
        # 越行程时按机械端点试夹；停稳、重锁仍基于物块原始识别位置。
        aim = self.g.tool(reachable)[:2,3] if at_push_limit else mean
        error = np.linalg.norm(aim-tool[:2])
        aligned = error <= self.l.capture_error and (
            not at_push_limit or abs(pose[0]-reachable[0]) <= PUSH_LIMIT_ARRIVAL_MM)
        height_ready = abs(tool[2]-grasp_z) <= min(self.l.height_tolerance,CLOSE_HEIGHT_TOLERANCE_MM)
        if at_push_limit:
            target = reachable
        elif aligned:
            # 已在夹取容差内，锁住前推/回转目标。反馈和圆心的微小变化不重设水平轴。
            if self.aligned_joints is None:
                self.aligned_joints = pose[[0,2]].copy()
            push,yaw = self.aligned_joints
            lift_goal = self.g.c['home_grip_z_mm']-grasp_z
            # 先切出本周期的升降步长，避免总步长缩放把锁定的水平目标又拉向反馈。
            lift_step = np.clip(lift_goal-pose[1],-4.,ALIGNED_DESCENT_STEP_MM)
            target = np.array([push,pose[1]+lift_step,yaw])
        else:
            self.aligned_joints = None
            target = self.visual_goal(pose,self.filtered_point,grasp_z)
        if closing:
            if error>self.l.capture_error+self.restart: return self.retreat(pose)
            self.phase='closing_stationary'
            if complete and aligned and height_ready:
                return 4,pose
            # 闭口期间保持高度，小误差继续修正，不追移动物块。
            target[1]=pose[1]+np.clip(reachable[1]-pose[1],-.5,.5)
            delta=target-pose
            target=pose+delta/max(1.,float(np.max(np.abs(delta)/[4.,1.,2.])))
            return 1,self.bounded(pose,target)
        self.phase='align_descend'
        if error>self.l.approach_error:
            target[1]=self.safe
            self.phase='align_high'
        if aligned and height_ready:
            self.phase='close_stationary'
            # 闭爪只保持已锁定的水平轴和当前高度；固件另有更小的闭爪步长限制。
            close_goal=pose.copy()
            close_goal[1]=reachable[1]
            if np.all(np.abs(target[[0,2]]-pose[[0,2]]) <= [4.,2.]):
                close_goal[[0,2]]=target[[0,2]]
            return 2,self.bounded(pose,close_goal)
        if self.aligned_joints is None:
            return 1,self.tracking_goal(pose,target,mean)
        return 1,self.bounded(pose,target,lift_step_mm=ALIGNED_DESCENT_STEP_MM)

    def confirmed_tracking_omega(self, stamp, point):
        # 单次圆心跳动不能把静止物块切进高速追踪。停止时最新一段即可撤销预测。
        if len(self.samples) < 2:
            return 0.
        (t0,p0), (t1,p1) = self.samples[-2], self.samples[-1]
        speeds = []
        for interval, before, after in ((t1-t0,p0,p1),(stamp-t1,p1,point)):
            a,b = before-self.disk_center, after-self.disk_center
            if not .03 <= interval <= self.l.max_frame_age or min(np.linalg.norm(a),np.linalg.norm(b)) < 60.:
                return 0.
            angle = math.atan2(a[0]*b[1]-a[1]*b[0], a@b)
            if angle >= -math.radians(.4):
                return 0.
            speeds.append(-angle/interval)
        return -min(*speeds,math.radians(120.)/self.move_seconds)

    def direct_step(self, pose, feedback_pose, point, grasp_z, closing, complete, predicted=None):
        """先对中再下降，下降和闭爪期间继续更新水平目标。"""
        if self.direct_grasp_z is not None:
            grasp_z = self.direct_grasp_z
        elif str(self.index) in self.descent_by_stop:
            grasp_z = self.g.c['home_grip_z_mm'] - self.descent_by_stop[str(self.index)]
        tool = self.g.tool(feedback_pose)[:3,3]
        aim = point if predicted is None else predicted
        requested = self.g.inverse(aim,grasp_z,pose[2])
        reachable = self.limit_push(requested)
        if predicted is not None and not self.g.corridor(pose,reachable):
            aim = point
            requested = self.g.inverse(aim,grasp_z,pose[2])
            reachable = self.limit_push(requested)
        limited = requested[0] != reachable[0]
        if limited:
            self.requested_push_mm = float(requested[0])
        if predicted is None and limited:
            aim = self.g.tool(reachable)[:2,3]
        error = float(np.linalg.norm(aim-tool[:2]))
        low = self.direct_descent_active or not self.at_travel_height(pose)
        if not self.direct_descent_active and len(self.samples) >= 2 and error <= (8. if low else 6.):
            self.anchor = point.copy()  # 仅标记下降已开始，关联仍使用最近圆心。
            self.direct_grasp_z = grasp_z  # 跟踪中跨扇区不改变本次夹取高度。
        descend = self.direct_descent_active
        height_goal = self.direct_height_goal(feedback_pose)
        if height_goal is not None:
            if closing and complete:
                self.phase = 'closing_stationary'
                return 4,pose.copy()
            # 已锁定下降后，到高度立即闭爪，不再等待水平误差二次验收。
            if not closing:
                self.phase = 'close_stationary'
                return 2,height_goal
        moving = predicted is not None and self.tracking_omega < 0.
        control_point = aim if moving else self.filtered_point
        target = reachable if limited else self.visual_goal(pose,control_point,grasp_z,moving=moving)
        if limited and self.center_only and not low:
            # 前推饱和只固定前推轴。高位回转仍按滤波后的圆心渐进对中，
            # 避免直接跟随带预测噪声的反解角度。
            target = reachable.copy()
            filtered_goal = self.visual_goal(pose,self.filtered_point,grasp_z)
            target[2] = filtered_goal[2]
            if not self.g.corridor(pose,target):
                target[2] = pose[2]
        if closing:
            # 闭爪期间仍修正水平位置，升降轴保持本次的夹取高度。
            target = pose + np.clip(target-pose,[-4.,-.5,-2.],[4.,.5,2.])
            self.phase = 'closing_stationary'
        elif descend:
            self.phase = 'align_descend'
        elif low:
            target[1] = pose[1]
            self.phase = 'align_low'
        else:
            target[1] = self.safe
            self.phase = 'align_high'
        if low or descend:
            target[0] = np.clip(target[0],pose[0]-4.,pose[0]+4.)
            target[2] = np.clip(target[2],pose[2]-2.,pose[2]+2.)
        if descend and not closing and self.full_descent:
            return 6,self.tracking_goal(pose,target,aim,lift_step_mm=max(DIRECT_DESCENT_STEP_MM,target[1]-pose[1]),hold_limits=(4.,2.))
        return 1,self.tracking_goal(pose,target,aim,lift_step_mm=DIRECT_DESCENT_STEP_MM if descend else 4.,
                                   hold_limits=(4.,2.) if low or descend or closing else (20.,8.))
