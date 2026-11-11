"""非副本Demo半环的离线几何检查；不把接触量换算成未经标定的夹持力。

半环尺寸来自output/ring-grasp-20261106/cad-read.txt。
张开运动暂以两半环平移参数化，不能代表齿轮连杆的实际闭合轨迹。
"""
import numpy as np

INNER = 14.7
OUTER = 21.0
BAND_HEIGHT = 14.1005050633883
ARC_DEG = 167.696
# CAD截面，忽略不到0.3mm的局部倒圆；单位mm，z从物块底面算起。
PROFILE = ((0.,25.), (8.,25.), (52.,15.), (60.,15.))


def material_radius(z):
    if not 0 <= z <= 60:
        return None
    return float(np.interp(z, [p[0] for p in PROFILE], [p[1] for p in PROFILE]))


def half_ring_faces(fraction, open_offset=17.3):
    """返回工具坐标中的半环内壁/外壁/端面，用于遮挡渲染。

    工具z=0暂定义为内壁高度中点。开口位移、轴向偏移必须实物标定。
    """
    faces=[]
    for sign in (-1,1):
        a=np.deg2rad(np.linspace(-ARC_DEG/2,ARC_DEG/2,49))
        shift=sign*open_offset*(1-float(np.clip(fraction,0,1)))
        rings=[]
        for z,r in ((-BAND_HEIGHT/2,INNER),(-BAND_HEIGHT/2,OUTER),
                    (BAND_HEIGHT/2,INNER),(BAND_HEIGHT/2,OUTER)):
            rings.append(np.c_[sign*r*np.cos(a)+shift,r*np.sin(a),np.full(len(a),z)])
        for i in range(len(a)-1):
            for u,v in ((0,1),(2,3),(0,2),(1,3)):
                faces.append(np.array([rings[u][i],rings[u][i+1],rings[v][i+1],rings[v][i]]))
        for i in (0,-1):faces.append(np.array([rings[k][i] for k in (0,1,3,2)]))
    return faces


def closed_contact(offset_xy, band_center_above_base):
    """完整包络所需径向让位量（保守上界），不是判定抓牢的阈值。

    半环缺口/材料弹性/摩擦/被推移均未验证；即便让位量很小也不判成功。
    轴向无重叠时直接标记无接触，不能当成零误差成功。
    """
    lo=max(0.,band_center_above_base-BAND_HEIGHT/2)
    hi=min(60.,band_center_above_base+BAND_HEIGHT/2)
    if hi<=lo:return dict(axial_overlap_mm=0.,required_radial_relief_mm=None)
    radius=material_radius(lo)  # 轮廓随高度单调不增，最低接触截面最宽。
    eccentricity=float(np.linalg.norm(offset_xy))
    return dict(axial_overlap_mm=hi-lo,material_contact_radius_mm=radius,
                required_radial_relief_mm=max(0.,radius+eccentricity-INNER),
                centered_interference_mm=max(0.,radius-INNER))


def plan_loaded_retract(start, remaining_xy, geometry, *, tray_yaw, raw_yaw_bounds,
                        clearance_mm):
    """离线检查带料回收。输入当前抓取关节姿态和盘上剩余物块的基座坐标。

    只在最高位搜索。输出前推、回转路点，每段只动一轴；同时检查收回后
    转向车载料盘的圆弧。模型仅覆盖物块的平面包络，盘转动后须重算。
    """
    start_push, _, start_yaw = map(float, start)
    obstacles = np.asarray(remaining_xy, float).reshape(-1, 2)
    push_min, push_max = geometry.c['validated_joint_box'][0]
    joint_yaw_min, joint_yaw_max = geometry.c['validated_joint_box'][2]
    yaw_min, yaw_max = raw_yaw_bounds
    base = geometry.c['base_radius_mm']
    scale = geometry.push_scale
    zero = geometry.c['yaw_zero_deg']
    sign = geometry.c['yaw_sign']
    tray = (10., tray_yaw)
    values = [start_push, start_yaw, tray_yaw, clearance_mm]
    if not np.isfinite(values).all() or not np.isfinite(obstacles).all() or clearance_mm <= 0:
        raise ValueError('INVALID LOADED RETRACT GEOMETRY')
    if not (push_min <= start_push <= push_max and push_min <= tray[0] <= push_max
            and joint_yaw_min <= yaw_min <= start_yaw <= yaw_max <= joint_yaw_max
            and joint_yaw_min <= tray_yaw <= joint_yaw_max):
        return None

    def segment_clearance(a, b):
        if not len(obstacles):
            return float('inf')
        angle = np.radians((np.asarray([a[1], b[1]])-zero)*sign)
        radius = base + scale*np.asarray([a[0], b[0]])
        if a[1] == b[1]:
            unit = np.array([np.cos(angle[0]), np.sin(angle[0])])
            closest_radius = np.clip(obstacles @ unit, *sorted(radius))
            closest = closest_radius[:, None]*unit
        else:
            # 在连续转动的角区间中投影，每个障碍取离圆弧最近的点。
            middle = angle.mean()
            obstacle_angle = np.arctan2(obstacles[:, 1], obstacles[:, 0])
            relative = (obstacle_angle-middle+np.pi) % (2*np.pi)-np.pi
            half_span = abs(angle[1]-angle[0])*.5
            closest_angle = middle+np.clip(relative, -half_span, half_span)
            closest = radius[0]*np.column_stack((np.cos(closest_angle), np.sin(closest_angle)))
        return float(np.min(np.linalg.norm(obstacles-closest, axis=1)))

    def route_clearance(route):
        return min(segment_clearance(a, b) for a, b in zip(route, route[1:]))

    start = (start_push, start_yaw)
    turn_push = 21. if start_push > 20. else tray[0]
    direct = [start, (turn_push, start_yaw), (turn_push, tray_yaw), tray]
    direct_clearance = route_clearance(direct)
    if direct_clearance >= clearance_mm:
        return direct, direct_clearance

    # 两侧都试。优先少转、少走；无法在限位内通过时交由调用者等盘面更新。
    exits = [(tray[0], yaw) for yaw in [*np.arange(yaw_min, yaw_max, 2), yaw_max]
             if segment_clearance((tray[0], yaw), tray) >= clearance_mm]
    best = None
    for push in sorted({start_push, tray[0], push_max, *np.arange(tray[0], push_max, 5)}):
        pivot = (push, start_yaw)
        entry_gap = segment_clearance(start, pivot)
        if entry_gap < clearance_mm:
            continue
        for inner in exits:
            bypass = (push, inner[1])
            route = [start, pivot, bypass, inner, tray]
            # 仅离线排序，权重用于比较路径长度，不预测运动耗时。
            cost = sum(abs(a[0]-b[0])+2*abs(a[1]-b[1]) for a, b in zip(route, route[1:]))
            if best is not None and cost > best[0][0]:
                continue
            gap = route_clearance(route)
            if gap < clearance_mm:
                continue
            if best is None or (cost, -gap) < best[0]:
                best = (cost, -gap), route
    return None if best is None else (best[1], -best[0][1])
