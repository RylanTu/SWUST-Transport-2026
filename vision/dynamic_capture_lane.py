"""原料近侧抓取通道：抬升返回→右侧等待→跟踪→越界重新返回。

左右是标定后的基座坐标约定，不按画面像素左右猜测。仅接受实测确认的
关节盒和通道配置。返回阶段绝不在低位横扫，不依赖识别持续可见。
"""
import numpy as np


class CaptureLane:
    def __init__(self, config, geometry):
        if config.get('validated') is not True:
            raise ValueError('CAPTURE LANE NEED CAL')
        self.geometry = geometry
        self.wait = np.asarray(config['wait_pose'], float)
        self.safe_lift = float(config['safe_lift_mm'])
        self.box = np.asarray(config['capture_xy_box'], float)
        self.loss_seconds = float(config['loss_seconds'])
        if (self.wait.shape != (3,) or self.box.shape != (2,2)
                or not np.isfinite(self.wait).all() or not np.isfinite(self.box).all()
                or not np.isfinite(self.safe_lift) or not .12 <= self.loss_seconds <= .5
                or np.any(self.box[:,0] >= self.box[:,1]) or self.safe_lift > self.wait[1]):
            raise ValueError('CAPTURE LANE CONFIG')
        raised = self.wait.copy(); raised[1] = self.safe_lift
        if not geometry.corridor(self.wait, raised):
            raise ValueError('CAPTURE LANE LIMIT')
        self.phase = 'raise'
        self.last_seen = None
        self.reason = 'initial positioning'
        # 已知目标越过出口后，回到标定的来料入口等待；不再重新遍历。
        # wait_pose按转盘实际转向标定，不能把图像左右当机械臂左右。
        self.entry_wait = False
        # 可选主动扫视：全部观察位必须处于同一个已验证净空高度。
        # 不提供时兼容旧的右侧等待；不能把仿真观察位默认套到实车。
        self.scan = None
        if config.get('scan_poses') is not None:
            self.scan = np.asarray(config['scan_poses'],float)
            if (self.scan.ndim!=2 or self.scan.shape[1]!=3 or not 2<=len(self.scan)<=8
                    or not np.isfinite(self.scan).all()
                    or np.any(np.abs(self.scan[:,1]-self.safe_lift)>.01)
                    or any(not geometry.corridor(q,q) for q in self.scan)):
                raise ValueError('CAPTURE SCAN POSES')
        self.scan_index=0
        self.scan_arrived=None
        self.scan_dwell=float(config.get('scan_dwell_seconds',.12))
        if not np.isfinite(self.scan_dwell) or not .08<=self.scan_dwell<=.5:
            raise ValueError('CAPTURE SCAN DWELL')
        self.arc=config.get('search_arc')
        if self.arc:
            center=np.asarray(self.arc['center_xy_mm'],float)
            values=np.array([self.arc['radius_mm'],self.arc['start_deg'],self.arc['end_deg'],self.arc['speed_deg_s']],float)
            if (center.shape!=(2,) or not np.isfinite(center).all() or not np.isfinite(values).all()
                    or values[0]<=0 or not 0<abs(values[2]-values[1])<=180 or not 0<values[3]<=180):
                raise ValueError('CAPTURE ARC CONFIG')
            # 逐角度验证整条观察圆弧，而不只验证两端；不允许扫进远侧不可达区。
            poses=[self.arc_pose(a) for a in np.linspace(values[1],values[2],181)]
            if any(not geometry.corridor(q,q) for q in poses):
                raise ValueError('CAPTURE ARC LIMIT')
            self.scan=np.array([poses[0],poses[-1]])
        self.reset_arc()

    def arc_pose(self, angle):
        radians=np.radians(angle)
        xy=np.asarray(self.arc['center_xy_mm'])+self.arc['radius_mm']*np.array([np.cos(radians),np.sin(radians)])
        z=self.geometry.c['home_grip_z_mm']-self.safe_lift
        return self.geometry.inverse(xy,z,self.wait[2])

    def reset_arc(self):
        self.arc_angle=self.arc['start_deg'] if self.arc else 0
        self.arc_direction=np.sign(self.arc['end_deg']-self.arc['start_deg']) if self.arc else 1
        self.arc_time=None

    def contains(self, point):
        point=np.asarray(point,float)
        return point.shape==(2,) and np.isfinite(point).all() and bool(
            np.all(point>=self.box[:,0]) and np.all(point<=self.box[:,1]))

    def recover(self, reason):
        if reason in ('target left capture lane','inverse target outside joint box'):
            self.entry_wait = True
        self.phase='raise';self.last_seen=None;self.reason=reason
        self.scan_index=0;self.scan_arrived=None
        self.reset_arc()

    def step(self, pose, now, candidate=None):
        """返回关节目标，或None表示允许原在线控制器跟随。

        启动/返回必须以反馈到达为准，不因发出抬升指令就横移。
        首次短暂丢图保持当前目标；超过配置时间再抬升返回。
        """
        pose=np.asarray(pose,float)
        if not self.geometry.corridor(pose,pose):
            raise ValueError('CAPTURE LANE FEEDBACK LIMIT')
        if not self.entry_wait and self.scan is not None and self.phase in ('raise','scan') and abs(pose[1]-self.safe_lift)<=.5:
            # 净空处已经看见目标就直接交给原Tracker连续确认，不强制先绕到右侧。
            # 低位恢复时不允许此捷径，必须先完成抬升。
            if candidate is not None and self.contains(candidate):
                self.phase='follow';self.last_seen=now;return None
        if self.phase=='follow':
            if candidate is not None:
                if not self.contains(candidate):
                    self.recover('target left capture lane')
                else:
                    self.last_seen=now;return None
            elif self.last_seen is not None and now-self.last_seen<=self.loss_seconds:
                return pose.copy()
            else:
                self.recover('target lost')
        if self.phase=='raise':
            target=pose.copy();target[1]=self.safe_lift
            if abs(pose[1]-self.safe_lift)>.5:
                return target
            self.phase='scan' if self.scan is not None and not self.entry_wait else 'return'
        if self.phase=='scan':
            if self.arc:
                goal=self.arc_pose(self.arc_angle)
                elapsed=0 if self.arc_time is None else min(.08,max(0,now-self.arc_time))
                self.arc_time=now
                # 等反馈追上当前小段后才推进，避免扫描轨迹先跑到另一端。
                if abs(pose[0]-goal[0])<=1 and abs(pose[2]-goal[2])<=.3:
                    lo=min(self.arc['start_deg'],self.arc['end_deg'])
                    hi=max(self.arc['start_deg'],self.arc['end_deg'])
                    self.arc_angle+=self.arc_direction*self.arc['speed_deg_s']*elapsed
                    # 只在沿当前方向抵达终点时折返；起点零时间步不能误翻转。
                    if ((self.arc_direction<0 and self.arc_angle<=lo)
                            or (self.arc_direction>0 and self.arc_angle>=hi)):
                        self.arc_angle=float(np.clip(self.arc_angle,lo,hi));self.arc_direction*=-1
                return self.arc_pose(self.arc_angle)
            target=self.scan[self.scan_index]
            arrived=abs(pose[0]-target[0])<=.5 and abs(pose[2]-target[2])<=.3
            if arrived:
                if self.scan_arrived is None:
                    self.scan_arrived=now
                elif now-self.scan_arrived>=self.scan_dwell:
                    self.scan_index=(self.scan_index+1)%len(self.scan)
                    self.scan_arrived=None
            else:
                self.scan_arrived=None
            return self.scan[self.scan_index].copy()
        if self.phase=='return':
            target=self.wait.copy();target[1]=self.safe_lift
            if abs(pose[0]-target[0])>.5 or abs(pose[2]-target[2])>.3:
                return target
            self.phase='prepare'
        if self.phase=='prepare':
            if abs(pose[1]-self.wait[1])>.5:
                return self.wait.copy()
            self.phase='wait'
        if self.phase=='wait':
            if candidate is not None and self.contains(candidate):
                self.entry_wait = False
                self.phase='follow';self.last_seen=now;return None
            return self.wait.copy()
        raise ValueError('CAPTURE LANE STATE')


def closure_path_clear(geometry, pose, goal, tracker, start, duration, radius, open_radius, tolerance):
    """保守检查闭合期间的中心偏差是否落在渐缩夹口内。

    指令角按真实角（用户约定），但指令轨迹仍受固件400°/s限速；线性轴按
    线性插值近似。不是接触动力学；radius与open_radius必须按夹持高度标定。
    不修改生产到位容差。只有剩余几何空间足够时允许最后短程截获。
    """
    if not 0 < radius < open_radius or not 0 < tolerance <= 3:
        raise ValueError('CLOSURE GEOMETRY')
    for fraction in np.linspace(0,1,9):
        q=np.asarray(pose)+(np.asarray(goal)-pose)*fraction
        q[2]=pose[2]+np.clip(goal[2]-pose[2],-400*duration*fraction,400*duration*fraction)
        tool=geometry.tool(q)[:2,3]
        point=tracker.predict(start+fraction*duration)
        aperture=open_radius+(radius-open_radius)*fraction
        if np.linalg.norm(tool-point)>aperture-radius+tolerance:
            return False
    return True


def rolling_closure_path_clear(geometry, pose, tracker, start, duration, period,
                               radius, open_radius, tolerance, axis_rates):
    """短目标连续闭合的名义滚动验算，不再假定首包覆盖整个闭合时间。

    每个刷新周期预测中点，以限制零阶保持的两侧误差；每5ms检查夹口余量。
    速度是标定配置，非实际到位保证。丢帧/超时仍由在线执行链独立处理。
    首包从旧反馈起算，比假定机构已提前到位保守，不使用模拟器真值。
    """
    rates=np.asarray(axis_rates,float)
    if (rates.shape!=(3,) or not np.isfinite(rates).all() or np.any(rates<=0)
            or not .01<=period<=.08 or not 0<radius<open_radius or not 0<tolerance<=3):
        raise ValueError('ROLLING CLOSURE CONFIG')
    q=np.asarray(pose,float).copy();goal=q.copy();next_update=0.;elapsed=0.
    while elapsed<duration-1e-9:
        if elapsed>=next_update-1e-9:
            xy=tracker.predict(start+elapsed+period/2)
            goal=geometry.inverse(xy,geometry.tool(pose)[2,3],q[2])
            if (not geometry.corridor(q,goal) or np.any(np.abs(goal-q)>[8,1.5,3])):
                return False
            next_update+=period
        step=min(.005,duration-elapsed,next_update-elapsed)
        q+=np.clip(goal-q,-rates*step,rates*step);elapsed+=step
        aperture=open_radius+(radius-open_radius)*elapsed/duration
        if np.linalg.norm(geometry.tool(q)[:2,3]-tracker.predict(start+elapsed))>aperture-radius+tolerance:
            return False
    return True
