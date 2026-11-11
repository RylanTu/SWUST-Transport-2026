"""带料退出的离线候选规划器；无相机、串口、设备控制副作用。

实际抓取点确定转盘相位，另外两个物块相差±120度。转速区间必须由
调用方提供，不能把4秒/120度的平均速度冒充瞬时速度上限。
只证明输入圆包络/误差界/速度界下的几何结果，不是实机碰撞认证。
"""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class EscapeModel:
    center: tuple
    base: float
    push_scale: float
    yaw_zero: float
    yaw_sign: float
    push_limits: tuple
    yaw_limits: tuple
    orbit: float
    tool_radius: float
    obstacle_radius: float
    margin: float
    position_error: float
    phase_error_deg: float
    clockwise_speed_max_deg_s: float
    push_speed_mm_s: float
    yaw_speed_deg_s: float

    def __post_init__(self):
        values = (*self.center, self.base, self.push_scale, self.yaw_zero, self.yaw_sign,
                  *self.push_limits, *self.yaw_limits, self.orbit, self.tool_radius,
                  self.obstacle_radius, self.margin, self.position_error, self.phase_error_deg,
                  self.clockwise_speed_max_deg_s, self.push_speed_mm_s, self.yaw_speed_deg_s)
        if (len(self.center) != 2 or not np.isfinite(values).all()
                or self.yaw_sign not in (-1, 1) or self.base <= 0 or self.push_scale <= 0
                or self.orbit <= 0 or min(self.tool_radius, self.obstacle_radius) <= 0
                or min(self.margin, self.position_error, self.phase_error_deg,
                       self.clockwise_speed_max_deg_s) < 0
                or min(self.push_speed_mm_s, self.yaw_speed_deg_s) <= 0
                or self.push_limits[0] >= self.push_limits[1]
                or self.yaw_limits[0] >= self.yaw_limits[1]):
            raise ValueError('INVALID ESCAPE MODEL')

    def xy(self, joints):
        q = np.asarray(joints, float)
        angle = np.radians((q[..., 1]-self.yaw_zero)*self.yaw_sign)
        radius = self.base+self.push_scale*q[..., 0]
        return radius[..., None]*np.stack((np.cos(angle), np.sin(angle)), axis=-1)


def ease(u):
    u = np.clip(u, 0., 1.)
    return u*u*u*(10+u*(-15+6*u))


def bezier(control, progress):
    s=np.asarray(progress)[...,None]
    degree=len(control)-1
    return sum(math.comb(degree,i)*(1-s)**(degree-i)*s**i*p for i,p in enumerate(control))


def normalized_speed_bound(control):
    """细分求速度上界，不把控制点差分的粗上界直接用于整段降速。

    采样间加入二阶导数解析上界/128，仍是上界而不是仅取离散最大值。
    五次进度最大一阶导数1.875，最大二阶导数10/sqrt(3)。
    """
    delta=np.diff(control,axis=0);degree=len(control)-1
    u=np.linspace(0.,1.,65)
    s=ease(u);ds=30*u*u*(1-u)*(1-u)
    velocity=degree*bezier(delta,s)*ds[:,None]
    second=(degree*(degree-1)*np.max(np.abs(np.diff(delta,axis=0)),axis=0)*1.875**2
            +degree*np.max(np.abs(delta),axis=0)*10/math.sqrt(3))
    return np.max(np.abs(velocity),axis=0)+second/128


@dataclass
class JointCurve:
    control: np.ndarray
    seconds: float

    def __post_init__(self):
        self.control = np.asarray(self.control, float)
        if (self.control.ndim != 2 or self.control.shape[1] != 2 or not 4<=len(self.control)<=8
                or not np.isfinite(self.control).all()
                or not math.isfinite(self.seconds) or self.seconds <= 0):
            raise ValueError('INVALID CURVE')

    def sample(self, seconds):
        return bezier(self.control,ease(np.asarray(seconds)/self.seconds))

    def derivative_bound(self):
        return normalized_speed_bound(self.control)/self.seconds


def make_curve(control, model):
    control = np.asarray(control, float)
    if control.ndim != 2 or control.shape[1] != 2 or not 4<=len(control)<=8 or not np.isfinite(control).all():
        raise ValueError('INVALID CONTROL POINTS')
    low = np.array([model.push_limits[0], model.yaw_limits[0]])
    high = np.array([model.push_limits[1], model.yaw_limits[1]])
    if (control < low).any() or (control > high).any():
        return None  # 不裁剪轨迹：裁剪会改变碰撞结论。
    bound = normalized_speed_bound(control)
    duration = max(.2, bound[0]/model.push_speed_mm_s, bound[1]/model.yaw_speed_deg_s)
    return JointCurve(control, duration)


def obstacle_arc_distance(xy, center, orbit, phase, time, model):
    """顺时针0～上界速度的所有可能相位；包含停车、重启和中途停车。

    右手平面坐标：基座X前、Y左，顺时针是角度减小。输入time从抓取
    相位时间戳起算，不能在抬升结束时重新置零。此函数保守地允许随时启停。
    """
    v = np.asarray(xy)-center
    angle = np.arctan2(v[...,1],v[...,0])
    radius = np.linalg.norm(v, axis=-1)
    phase_error = math.radians(model.phase_error_deg)
    span = np.radians(model.clockwise_speed_max_deg_s)*np.asarray(time)
    middle = phase-span*.5
    half = span*.5+phase_error
    relative = (angle-middle+np.pi)%(2*np.pi)-np.pi
    delta = np.maximum(0., np.abs(relative)-half)
    return np.sqrt(np.maximum(0., radius*radius+orbit*orbit-2*radius*orbit*np.cos(delta)))


def check_curve(curve, target_xy, elapsed, model, step=.02):
    """返回连续时间圆包络的保守间隙下界；负值不通过。

    样本间扣除工具速度上界与障碍速度上界之和乘半步长，避免仅检查
    离散节点而漏掉中间穿越。position_error需覆盖真实轴跟随和定位误差。
    """
    if elapsed < 0 or not math.isfinite(elapsed) or step <= 0 or not math.isfinite(step):
        raise ValueError('INVALID TIME')
    target = np.asarray(target_xy, float)
    if target.shape != (2,) or not np.isfinite(target).all():
        raise ValueError('INVALID TARGET')
    center = np.asarray(model.center)
    radial = target-center
    if abs(np.linalg.norm(radial)-model.orbit) > model.position_error:
        return -math.inf  # 抓取点与盘心几何不一致，不能硬投影后宣称通过。
    phase = math.atan2(radial[1], radial[0])
    count = max(2, math.ceil(curve.seconds/step)+1)
    times = np.linspace(0., curve.seconds, count)
    q = curve.sample(times)
    xy = model.xy(q)
    distance = np.minimum(
        obstacle_arc_distance(xy, center, model.orbit, phase+2*math.pi/3, elapsed+times, model),
        obstacle_arc_distance(xy, center, model.orbit, phase-2*math.pi/3, elapsed+times, model))
    push_speed,yaw_speed = curve.derivative_bound()
    max_radius = model.base+model.push_scale*float(np.max(curve.control[:,0]))
    tool_speed = model.push_scale*push_speed+max_radius*math.radians(yaw_speed)
    obstacle_speed = model.orbit*math.radians(model.clockwise_speed_max_deg_s)
    interpolation_allowance = (tool_speed+obstacle_speed)*(times[1]-times[0])*.5
    required = model.tool_radius+model.obstacle_radius+model.margin+model.position_error
    return float(np.min(distance)-required-interpolation_allowance)


def plan_escape(start, target_xy, elapsed, model):
    """两侧候选都试，只返回已检查的退出段；不包含车载料盘放料路径。

    末端必须完全离开原料盘的任意相位扫掠带，随后另作车载障碍检查。
    单条曲线无中间停车。速度上限只决定时长，不增大硬件限速来绕过失败。
    """
    start = np.asarray(start, float)
    if start.shape != (2,) or not np.isfinite(start).all():
        raise ValueError('INVALID START')
    target_xy = np.asarray(target_xy, float)
    if target_xy.shape != (2,) or not np.isfinite(target_xy).all():
        raise ValueError('INVALID TARGET')
    if elapsed < 0 or not math.isfinite(elapsed):
        raise ValueError('INVALID TIME')
    if np.linalg.norm(model.xy(start)-target_xy) > model.position_error:
        return None
    candidates = []
    outer = (model.orbit+model.tool_radius+model.obstacle_radius
             +model.margin+model.position_error)
    for side in (-1,1):
        for offset in (45.,60.,75.):
            for push in (model.push_limits[0],55.,110.,model.push_limits[1]):
                end = np.array([push,model.yaw_zero+side*offset])
                if np.linalg.norm(model.xy(end)-model.center) <= outer:
                    continue
                for bend in (0., side*15., side*30.):
                    for mid_push in (start[0],push,model.push_limits[1]):
                        control = [start, [mid_push,start[1]+bend],
                                   [push,end[1]],end]
                        curve = make_curve(control,model)
                        if curve is None:
                            continue
                        candidates.append((curve.seconds,side,curve))
    # 时长升序：第一个通过的是这个有限候选集合中最快的，不声称全局最优。
    for seconds,side,curve in sorted(candidates,key=lambda c:c[0]):
        gap = check_curve(curve,target_xy,elapsed,model)
        if gap > 0:
            return dict(curve=curve, side=side, clearance_lower_bound_mm=gap,
                        scope='原料盘退出段的参数化圆包络验证，非完整机构/车载放料验收')
    return None


def plan_return(start, target_xy, elapsed, destination, model):
    """整段连续回车候选，含退出后的转向，不把退出终点当作全程通过。

    这里仍只检查原料盘上另外两块；车载物块/夹爪完整外形必须由另一层
    检查，不能直接部署。两种初始绕向由控制点的回转方向产生。
    """
    start, target_xy, destination = (np.asarray(q,float) for q in (start,target_xy,destination))
    if any(q.shape != (2,) or not np.isfinite(q).all() for q in (start,target_xy,destination)):
        raise ValueError('INVALID RETURN POSE')
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError('INVALID TIME')
    if np.linalg.norm(model.xy(start)-target_xy) > model.position_error:
        return None
    candidates=[]
    for bend in (-30.,-15.,0.,15.,30.):
        for p1 in (model.push_limits[0],55.,110.,start[0],model.push_limits[1]):
            for p2 in (55.,110.,model.push_limits[1]):
                for end_angle in (destination[1],destination[1]+20.,destination[1]+40.):
                    curve=make_curve([start,[p1,start[1]+bend],[p2,end_angle],destination],model)
                    if curve is not None:
                        candidates.append((curve.seconds,bend,curve))
    # 保留沿盘心内侧穿出的候选，但不把盘心附近假定为永远安全。
    # 六控制点仍是一条曲线，没有在盘心或退出点重新计时/缓启动。
    for cross_push in (80.,110.,125.,150.):
        for inner_push in (model.push_limits[0],25.,55.):
            for shift in (-15.,0.,15.):
                control=[start,[cross_push,model.yaw_zero+shift],
                         [cross_push,model.yaw_zero+shift],
                         [inner_push,model.yaw_zero],
                         [110.,destination[1]+40.],destination]
                curve=make_curve(control,model)
                if curve is not None:
                    candidates.append((curve.seconds,shift,curve))
    for seconds,bend,curve in sorted(candidates,key=lambda c:c[0]):
        gap=check_curve(curve,target_xy,elapsed,model)
        if gap>0:
            return dict(curve=curve,initial_bend_deg=bend,clearance_lower_bound_mm=gap,
                        scope='整段回车仅检查原料盘障碍，车载料盘障碍尚未验收')
    return None
