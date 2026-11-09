"""三停位标定：人工对中后读取机械姿态，不用仿真位置冒充实测。

记录不驱动机构。复测必须先移开再重新对中；运行仍用新图定位，
此处的中心只用于安排观察位和限定搜索邻域。
"""
import copy
import math
import uuid
import numpy as np
from motion_calibration import digest


def source_context(model):
    evidence = copy.deepcopy(model.data['evidence'])
    evidence.pop('capture_trials', None)
    return digest(dict(settings=model.data['settings'],
                       lens=model.lenses.profile('gripper'),
                       hand=model.data['hand'], evidence=evidence))


def xy_from_pose(settings, pose):
    values = np.asarray([pose[k] for k in ('push_mm','lift_mm','yaw_deg')], float)
    if not np.isfinite(values).all() or not (1 <= values[0] <= 190 and
            0 <= values[1] <= 135 and 0 <= values[2] <= 360):
        raise ValueError('当前机械姿态无效')
    radius = settings['base_radius_mm'] + values[0]
    angle = math.radians((values[2]-settings['yaw_zero_deg'])*settings['yaw_sign'])
    return [radius*math.cos(angle), radius*math.sin(angle)]


def record(model, pose, slot, verify, confirmed, note):
    if isinstance(slot, bool) or slot not in (1,2,3):
        raise ValueError('选择停位1、2或3')
    if confirmed is not True or not isinstance(verify, bool) or not str(note).strip():
        raise ValueError('确认圆环夹爪已对中静止物块，并填写测量记录')
    store = model.data.setdefault('workflow', {}).setdefault('indexed_stops', {})
    key = str(slot)
    xy = xy_from_pose(model.data['settings'], pose)
    ctx = source_context(model)
    if verify:
        row = store.get(key)
        if not row or row['context'] != ctx:
            raise ValueError('先记录当前配置下的该停位')
        error = float(np.linalg.norm(np.array(xy)-row['xy_mm']))
        if error > 2:
            raise ValueError('独立复测偏差超过2mm，检查对中与机械映射')
        row['verification'] = dict(pose=copy.deepcopy(pose), xy_mm=xy,
                                   error_mm=error, note=note, record_id=uuid.uuid4().hex)
    else:
        store[key] = dict(context=ctx, pose=copy.deepcopy(pose), xy_mm=xy,
                          note=note, verification=None, record_id=uuid.uuid4().hex)
    # 改变停位后必须重做试抓；保留历史记录供追溯，不静默删除失败。
    model.data['evidence']['capture_trials'] = []
    model.invalidate()
    model.save()
    return copy.deepcopy(store[key])


def build(model, config):
    from dynamic_pick_service import Geometry
    from dynamic_grasp import Limits
    from indexed_stop_pick import IndexedStopPick
    rows = model.data.get('workflow', {}).get('indexed_stops', {})
    ctx = source_context(model)
    if any(str(i) not in rows or rows[str(i)]['context'] != ctx or
           not rows[str(i)].get('verification') for i in (1,2,3)):
        raise ValueError('先记录三个停位并分别移开、重新对中复测')
    result = copy.deepcopy(config['indexed_search'])
    result.update(validated=True, centers_xy_mm=[rows[str(i)]['xy_mm'] for i in (1,2,3)])
    points = np.asarray(result['centers_xy_mm'])
    if min(np.linalg.norm(points[i]-points[j]) for i,j in ((0,1),(0,2),(1,2))) <= 2*result['search_radius_mm']:
        raise ValueError('三停位搜索邻域重叠，检查是否重复记录同一位置')
    if abs(float(np.linalg.det(np.stack([points[1]-points[0],points[2]-points[0]])))) < 1:
        raise ValueError('三停位退化为直线，无法确定顺时针顺序')
    geometry = Geometry(config)
    strategy = IndexedStopPick(result, geometry, Limits(**config['limits']))
    # 高位观察和各物料夹持高度都必须在已实测的完整关节盒内。
    for point, observer in zip(points, strategy.observers):
        for material in config['materials'].values():
            grip = geometry.inverse(point, material['grasp_z_mm'], observer[2])
            if not geometry.corridor(observer, grip):
                raise ValueError('停位下降路径超出已标定工作域')
    for row in rows.values():
        for pose in (row['pose'], row['verification']['pose']):
            z = config['home_grip_z_mm']-pose['lift_mm']
            if min(abs(z-m['grasp_z_mm']) for m in config['materials'].values()) > 2:
                raise ValueError('记录姿态不是已标定物料的夹持高度，请核对圆环底端位置')
    result['calibration_records'] = copy.deepcopy(rows)
    return result
