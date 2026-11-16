"""转盘停留窗口：基座毫米坐标观测，不把预测当停稳证据。"""
import math
import numpy as np
from collections import deque

class PickCadence:
    def __init__(self, config):
        self.enabled=bool(config.get('enabled',False))
        self.move=float(config.get('move_seconds',4))
        self.dwell=float(config.get('dwell_seconds',4))
        self.budget=float(config.get('pick_budget_seconds',1.5))
        self.margin=float(config.get('margin_seconds',.3))
        if not all(math.isfinite(x) and 0<x<=30 for x in (self.move,self.dwell,self.budget,self.margin)) or self.budget+self.margin>=self.dwell or self.budget>25.5:
            raise ValueError('停留时间必须大于抓取预算与余量之和，各参数须在0至30秒之间')
        self.samples=deque();self.stop_start=None;self.anchor=None;self.seen_motion=False
        self.last_stamp=None;self.moving=False

    def observe(self, stamp, point):
        if self.last_stamp is not None and stamp<=self.last_stamp:return
        if self.last_stamp is not None and stamp-self.last_stamp>.5:
            self.samples.clear();self.stop_start=None;self.anchor=None;self.seen_motion=False
        self.last_stamp=stamp
        point=np.asarray(point,float)
        self.samples.append((stamp,point.copy()))
        # 至少保留三条不同时间的观测；慢帧率下不能先裁成两帧再要求三帧。
        # 连续帧间隔仍须 <=0.5s，最老样本距当前至多约1s。
        while len(self.samples)>3 and stamp-self.samples[0][0]>.35:self.samples.popleft()
        if self.anchor is not None and np.linalg.norm(point-self.anchor)>4:
            self.stop_start=None;self.anchor=None;self.seen_motion=True;self.moving=True
        if len(self.samples)<3 or stamp-self.samples[0][0]<.16:return
        ts=np.array([r[0] for r in self.samples]);xy=np.array([r[1] for r in self.samples]);ts-=ts.mean()
        speed=np.linalg.norm((ts[:,None]*(xy-xy.mean(0))).sum(0)/(ts@ts))
        spread=np.max(np.linalg.norm(xy-xy.mean(0),axis=1))
        if speed>15 or spread>4:
            self.seen_motion=True;self.moving=True;self.stop_start=None;self.anchor=None
        elif speed<=8 and spread<=2:
            self.moving=False
            if self.stop_start is None and self.seen_motion:
                # 采用窗口最早帧，保守计入确认停稳的延迟，不从最后一帧重新计时。
                self.stop_start=self.samples[0][0];self.anchor=xy.mean(0)

    def remaining(self, now):
        if self.stop_start is None or self.last_stamp is None or now-self.last_stamp>.5:return 0.
        return max(0.,self.dwell-(now-self.stop_start)-self.margin)

    def can_pick(self,now):return self.remaining(now)>=self.budget

    def status(self, now):
        """日志使用真实节拍状态，区别于旧停稳控制器的stopped字段。"""
        if self.last_stamp is None or now-self.last_stamp>.5:return 'stale'
        if self.moving:return 'moving'
        if self.stop_start is None:return 'waiting_stop' if self.seen_motion else 'unknown_phase'
        return 'ready' if self.can_pick(now) else 'window_short'

    def wire_window(self,now):
        # 两个字节均为100ms单位：剩余时间向下取整，所需预算向上取整。
        # 超过25.5秒的剩余时间保守截短，不可截短预算。
        budget=int(math.ceil(self.budget*10))
        if budget>255:raise ValueError('抓取预算超过协议上限25.5秒')
        return (budget<<8)|min(255,max(0,int(self.remaining(now)*10)))

    def next_stop(self, point, center, centers):
        a=math.atan2(point[1]-center[1],point[0]-center[0])
        angles=np.arctan2(centers[:,1]-center[1],centers[:,0]-center[0])
        clockwise=(a-angles)%(2*math.pi)
        # 停在参考点附近时沿用该位置；转动中选顺时针前方最近的固定停位。
        if not self.moving:return int(np.argmin(np.linalg.norm(centers-point,axis=1)))
        return int(np.argmin(clockwise))
