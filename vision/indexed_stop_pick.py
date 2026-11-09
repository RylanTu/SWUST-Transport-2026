"""三停位主动遍历与停留抓取。输入是曝光姿态反解后的基座坐标，不是像素。

停位只限定搜索邻域，抓取点来自新图。顺时针推断仅决定下一观察位，
不能替代颜色识别或停稳验收。所有速度/误差门限是待实车验证的初值。
"""
from collections import deque
import math
import numpy as np
from dynamic_grasp import pixel_to_base


class IndexedStopPick:
    def __init__(self, config, geometry, limits):
        if not config or config.get('validated') is not True:
            raise ValueError('INDEXED STOPS NEED CAL')
        self.g, self.l = geometry, limits
        self.centers = np.asarray(config['centers_xy_mm'], float)
        if self.centers.shape != (3, 2) or not np.isfinite(self.centers).all():
            raise ValueError('INDEXED THREE CENTERS')
        self.safe = float(config.get('safe_lift_mm', 0))
        self.neighborhood = float(config.get('search_radius_mm', 20))
        self.observe_time = float(config.get('observe_seconds', .20))
        self.stop_time = float(config.get('stop_seconds', .16))
        self.stop_spread = float(config.get('stop_spread_mm', 1.5))
        self.stop_speed = float(config.get('stop_speed_mm_s', 6))
        self.restart = float(config.get('restart_mm', 2.5))
        values = [self.safe, self.neighborhood, self.observe_time, self.stop_time,
                  self.stop_spread, self.stop_speed, self.restart]
        if not np.isfinite(values).all() or self.safe < 0 or min(values[1:]) <= 0:
            raise ValueError('INDEXED PARAMETERS')
        # 基座XY为右手系，按负极角排序即从上方看顺时针；不依赖相机左右。
        center = self.centers.mean(axis=0)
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
        self.locked = None
        self.recovering = False
        self.phase = 'scan'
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
            a = 2*(self.centers[1:]-self.centers[0])
            b = (self.centers[1:]**2).sum(axis=1)-(self.centers[0]**2).sum()
            disk_center = np.linalg.solve(a,b)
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

    def overview_step(self, pose, stamp, points, color_points):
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
        candidates=[np.asarray(p) for p in points if np.asarray(p).shape==(2,)
                    and np.isfinite(p).all()
                    and np.min(np.linalg.norm(self.centers-p,axis=1))<=self.neighborhood]
        if len(candidates)==1:
            self.index=int(np.argmin(np.linalg.norm(self.centers-candidates[0],axis=1)))
            self.overview_reason='target_found'
        elif stamp-self.overview_started < self.observe_time:
            return 1,pose.copy()
        else:
            self.overview_reason='partial_or_empty_fov'
        self.overview_pending=False
        self.reset_observation()
        self.arrived=None
        self.phase='overview_to_stop'
        return 1,self.bounded(pose,self.observers[self.index])

    def reset_observation(self):
        self.samples.clear()
        self.anchor = None

    def next_index(self, current):
        return self.order[(self.order.index(int(current))+1)%3]

    def bounded(self, pose, goal):
        if not self.g.corridor(pose, goal):
            raise ValueError('INDEXED MOTION LIMIT')
        delta = goal-pose
        # 全轴共享步长比例，不逐轴裁剪改变移动方向。
        scale = max(1., float(np.max(np.abs(delta)/[20., 4., 8.])))
        return pose+delta/scale

    def retreat(self, pose):
        self.recovering = True
        self.reset_observation()
        goal = pose.copy(); goal[1] = self.safe
        self.phase = 'raise_research'
        return 5, self.bounded(pose, goal)

    def advance_after_restart(self, pose, closing):
        """锁定顺时针下一站，禁止途中旧位置的候选把相机拉回去。"""
        self.next_stop=self.next_index(self.locked)
        self.index=self.next_stop;self.next_deadline=None;self.arrived=None
        self.reset_observation()
        if closing or pose[1]>self.safe+self.l.height_tolerance:
            return self.retreat(pose)
        self.locked=None
        self.phase='move_next_stop'
        return 1,self.bounded(pose,self.observers[self.next_stop])

    def step(self, pose, stamp, points, now, material, closing=False, complete=False, color_points=None):
        pose = np.asarray(pose, float)
        if stamp == self.last_stamp:
            return None  # 重复帧不能增加停稳证据或完成闭爪。
        if now-stamp > self.l.max_frame_age or now < stamp:
            return self.retreat(pose)
        if self.last_stamp is not None and (stamp <= self.last_stamp or stamp-self.last_stamp > self.l.max_frame_age):
            self.reset_observation()
        self.last_stamp = stamp
        if self.overview_pending and not closing:
            return self.overview_step(pose,stamp,points,color_points)
        if self.recovering:
            if abs(pose[1]-self.safe) > self.l.height_tolerance:
                return self.retreat(pose)
            self.recovering = False
            if self.next_stop is not None:
                self.index = self.next_stop
            elif self.locked is not None:
                self.index = self.next_index(self.locked)
            self.locked = None; self.arrived = None
        if self.next_stop is not None:
            goal=self.observers[self.next_stop]
            if np.max(np.abs(goal-pose)/[2.,1.,.8])>1:
                self.phase='move_next_stop'
                return 1,self.bounded(pose,goal)
            self.visited.add(int(self.next_stop))
            if self.next_deadline is None:self.next_deadline=stamp+self.next_wait
            if stamp>=self.next_deadline:
                # 漏看一次转动或推断失效时才恢复遍历，不能无限等在空位置。
                self.next_stop=None;self.next_deadline=None;self.reset_observation()
            else:
                points=[p for p in points if np.asarray(p).shape==(2,) and np.isfinite(p).all()
                        and np.linalg.norm(np.asarray(p)-self.centers[self.next_stop])<=self.neighborhood]
                if not points:
                    self.phase='wait_next_stop'
                    return 1,pose.copy()
        candidates = [np.asarray(p,float) for p in points if np.asarray(p).shape==(2,) and np.isfinite(p).all()
                      and np.min(np.linalg.norm(self.centers-p,axis=1)) <= self.neighborhood]
        point = candidates[0] if len(candidates)==1 else None
        if self.anchor is not None and candidates:
            # 闭爪会产生额外边缘候选，只关联原停稳锚点附近的目标颜色。
            nearest=min(candidates,key=lambda p:np.linalg.norm(p-self.anchor))
            if np.linalg.norm(nearest-self.anchor)<=self.restart:
                point=nearest
        if point is None:
            self.reset_observation()
            if closing or pose[1] > self.safe+self.l.height_tolerance:
                return self.retreat(pose)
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
        slot = int(np.argmin(np.linalg.norm(self.centers-point,axis=1)))
        if self.locked is not None and slot != self.locked:
            if closing or pose[1] > self.safe+self.l.height_tolerance:
                return self.retreat(pose)
            self.reset_observation()
        if self.anchor is not None and np.linalg.norm(point-self.anchor) > self.restart:
            return self.advance_after_restart(pose,closing)
        self.locked = slot; self.index = slot; self.arrived = None
        self.samples.append((stamp,point.copy()))
        while len(self.samples)>2 and stamp-self.samples[1][0] >= self.stop_time:
            self.samples.popleft()
        stable = False
        if len(self.samples)>=4 and stamp-self.samples[0][0]>=self.stop_time:
            ts=np.array([r[0] for r in self.samples]); xy=np.array([r[1] for r in self.samples])
            ts-=ts.mean()
            speed=np.linalg.norm((ts[:,None]*(xy-xy.mean(axis=0))).sum(axis=0)/(ts@ts))
            stable = np.max(np.linalg.norm(xy-xy.mean(axis=0),axis=1))<=self.stop_spread and speed<=self.stop_speed
        # 停稳建立后以固定锚点监测重启，避免下降透视/边缘噪声使速度门限反复抖动。
        # 锚点不随帧移动，因此缓慢累计漂移也不能无限续期停稳状态。
        stable = stable or self.anchor is not None
        tool = self.g.tool(pose)[:3,3]
        if not stable:
            if closing or pose[1] > self.safe+self.l.height_tolerance:
                return self.retreat(pose)
            self.phase = 'observe_stop'
            # 目标未停时只在高位调整观察中心，禁止下降/闭爪。
            return 1, self.bounded(pose,self.g.inverse(point,self.g.c['home_grip_z_mm']-self.safe,pose[2]))
        mean = np.mean([r[1] for r in self.samples],axis=0)
        if self.anchor is None: self.anchor=mean.copy()
        self.next_stop=None;self.next_deadline=None
        error=np.linalg.norm(mean-tool[:2])
        target=self.g.inverse(mean,material['grasp_z_mm'],pose[2])
        if closing:
            if error>self.l.capture_error+self.restart: return self.retreat(pose)
            self.phase='closing_stationary'
            if complete and error<=self.l.capture_error and abs(tool[2]-material['grasp_z_mm'])<=self.l.height_tolerance:
                return 4,pose
            # 闭口期间保持高度，小误差继续修正，不追移动物块。
            target[1]=pose[1]
            delta=target-pose
            target=pose+delta/max(1.,float(np.max(np.abs(delta)/[4.,1.,2.])))
            return 1,self.bounded(pose,target)
        if error>self.l.approach_error: target[1]=self.safe
        self.phase='align_descend'
        if error<=self.l.capture_error and abs(tool[2]-material['grasp_z_mm'])<=self.l.height_tolerance:
            self.phase='close_stationary'
            return 2,pose.copy()
        return 1,self.bounded(pose,target)
