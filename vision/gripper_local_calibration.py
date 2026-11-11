"""毫米点阵局部夹爪标定。只计算建议，不发送动作；独立保存，不清除三圆。"""
import json
from datetime import datetime, timezone
import cv2
import numpy as np


def stamp():
    return datetime.now(timezone.utc).isoformat()


def empty_group(group):
    """只有完全未采样的分组可换基准；中心本身也属于已保存数据。"""
    return (not group.get('points') and group.get('center_uv') is None
            and not group.get('samples') and not group.get('report')
            and not group.get('joint_report'))


def local_pose(panel):
    """纸面映射允许手摆前推；未知位置保存为null，不能拿来拟合轴响应。"""
    pose = panel.motion('query', 0, False)
    if pose.get('uncertain'):
        raise ValueError('动作状态未知，请先核对实物')
    if pose.get('ready'):
        return pose
    lift = panel.motion('lift_query', 0, False)
    yaw = panel.motion('servo_query', 0, False)
    push = panel.motion('push_query', 0, False)
    if not lift.get('lift_ready') or lift.get('uncertain') or yaw.get('uncertain') or push.get('uncertain'):
        raise ValueError('先确认独立升降最高位，读取有效升降位置')
    return dict(push_mm=push['push_mm'] if push.get('push_ready') else None,
                lift_mm=lift['lift_mm'], yaw_deg=yaw['yaw_deg'])


def context(model):
    from motion_calibration import digest
    p = model.lenses.profile('gripper')
    return digest({k: p.get(k) for k in ('lens', 'size', 'device_binding')})


def path(model):
    return model.path.with_name('gripper_local_mapping.json')


def load(model):
    p = path(model)
    return json.loads(p.read_text(encoding='utf8')) if p.exists() else dict(version=2, method='manual_dot_grid', groups={})


def save(model, store):
    p = path(model)
    temp = p.with_suffix('.tmp')
    temp.write_text(json.dumps(store, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
    temp.replace(p)


def fit(group):
    """固定棋盘点的像素变化=J×关节变化；纠偏为−J逆×目标中心偏差。"""
    ref = group['reference']
    rows = group['samples']
    train = [r for r in rows if not r['validation']]
    valid = [r for r in rows if r['validation']]
    if len(train) < 4 or len(valid) < 2:
        raise ValueError('至少4个训练样本（前推正负、回转正负）及2个独立验收样本')
    q0 = np.asarray(ref['pose'])[[0, 2]]
    uv0 = np.asarray(ref['uv'])
    q = np.asarray([np.asarray(r['pose'])[[0, 2]]-q0 for r in train])
    if any(not (q[:,i].min() < 0 < q[:,i].max()) for i in (0,1)):
        raise ValueError('前推和回转均需要基准两侧的样本')
    scale = np.max(np.abs(q), axis=0)
    if np.linalg.matrix_rank(q/scale) < 2 or np.linalg.cond(q/scale) > 30:
        raise ValueError('两个轴采样退化，请分别前推和回转')
    uv = np.asarray([r['uv'] for r in train])-uv0
    # Jetson 旧版 NumPy 需要数值阈值；与新版默认规则一致。
    j = np.linalg.lstsq(q, uv, rcond=np.finfo(float).eps * max(q.shape))[0].T
    if np.linalg.cond(j*scale) > 30:
        raise ValueError('像素响应方向无法区分，重新采样')
    # 大棋盘局部像素→毫米映射只用于误差验收，不作为机械臂绝对坐标。
    h = np.asarray(ref['pixel_to_board'])
    def mm(pixel):
        a=h @ np.r_[pixel,1.]; return a[:2]/a[2]
    errors=[]
    for r in valid:
        pred=uv0+j @ (np.asarray(r['pose'])[[0,2]]-q0)
        errors.append(float(np.linalg.norm(mm(pred)-mm(r['uv']))))
    return dict(jacobian_px_per_joint=j.tolist(), correction_joint_per_px=(-np.linalg.inv(j)).tolist(),
                center_uv=ref['uv'], pose=ref['pose'], validation_errors_mm=errors,
                passed=max(errors)<=2, training_count=len(train), validation_count=len(valid),
                joint_delta_bounds=np.column_stack((q.min(axis=0),q.max(axis=0))).tolist(),
                coordinate_space='undistorted_native', units=['mm','degree'], fitted_at=stamp(),
                scope='仅本高度、物块顶面高度及局部前推/回转区域；不得用于其他高度或全局搜索')


def project(h, uv):
    a = np.asarray(h, float) @ np.r_[uv, 1.]
    if not np.isfinite(a).all() or abs(a[2]) < 1e-9:
        raise ValueError('映射在该点无效')
    return a[:2]/a[2]


def fit_plane(group):
    """去畸变原图像素→纸上毫米；独立点不参与拟合，不丢弃坏点伪造通过。"""
    train = [r for r in group['points'] if not r['validation']]
    valid = [r for r in group['points'] if r['validation']]
    if len(train) < 6 or len(valid) < 2:
        raise ValueError('至少6个训练点和2个独立验收点，分布在画面四周及中心')
    uv = np.asarray([r['uv'] for r in train], float)
    xy = np.asarray([r['xy_mm'] for r in train], float)
    for a in (uv, xy):
        singular = np.linalg.svd(a-a.mean(axis=0), compute_uv=False)
        if singular[-1] < 1e-6 or singular[0]/singular[-1] > 100:
            raise ValueError('点阵分布退化，请选择不共线、覆盖二维区域的点')
    h, _ = cv2.findHomography(uv, xy, 0)
    if h is None or not np.isfinite(h).all() or abs(np.linalg.det(h)) < 1e-12:
        raise ValueError('点阵映射求解失败')
    hull=cv2.convexHull(uv.astype(np.float32))
    def inside(p):return cv2.pointPolygonTest(hull,tuple(map(float,p)),False)>=0
    center=group.get('center_uv')
    if center is None: raise ValueError('先在冻结图上标记真实夹爪中心')
    if not inside(center):raise ValueError('夹爪中心在训练区域之外，请补充周围训练点')
    if any(not inside(r['uv']) for r in valid):raise ValueError('验收点在训练区域之外，请扩大训练覆盖范围')
    errors=[float(np.linalg.norm(project(h,r['uv'])-r['xy_mm'])) for r in valid]
    training_errors=[float(np.linalg.norm(project(h,r['uv'])-r['xy_mm'])) for r in train]
    return dict(pixel_to_board=h.tolist(),center_uv=center,center_xy_mm=project(h,center).tolist(),
                validation_errors_mm=errors,training_errors_mm=training_errors,
                passed=max(errors+training_errors)<=2,training_count=len(train),validation_count=len(valid),
                coordinate_space='undistorted_native',valid_pixel_hull=hull.reshape(-1,2).tolist(),
                pose=group['base']['pose'],fitted_at=stamp(),
                scope='仅本相机姿态和纸面高度；纸面XY不是底盘XY，不能直接发送给电机')


def execute(panel, action, data):
    from motion_calibration_panel import frame
    import uuid
    m=panel.advanced
    store=load(m)
    if action=='status': return store
    name=str(data.get('group','')).strip()
    if not name or len(name)>60:raise ValueError('填写分组，例如近侧-高位')
    group=store['groups'].get(name)
    if group and group.get('method')!='manual_dot_grid':
        raise ValueError('这是旧棋盘分组，请换一个分组名；旧数据保留')
    if group and group['context']!=context(m):raise ValueError('镜头配置改变，请新建分组')
    if action=='freeze':
        if data.get('confirmed') is not True:raise ValueError('请确认点阵纸与底盘固定、机构停稳')
        before=local_pose(panel)
        image,meta=frame(panel,'gripper')
        _,k,d=m.lens('gripper')
        image=cv2.undistort(image,k,d)
        after=local_pose(panel)
        keys=('push_mm','lift_mm','yaw_deg')
        pose=[before[a] for a in keys]
        if (not np.isfinite(pose[1:]).all() or
            any((before[a] is None) != (after[a] is None) or
                (before[a] is not None and (not np.isfinite(before[a]) or
                 not np.isfinite(after[a]) or abs(before[a]-after[a])>.1)) for a in keys)):
            raise ValueError('采样期间姿态变化或无效')
        if meta.get('epoch') is None or meta.get('sequence') is None:raise ValueError('缺少帧身份')
        if group and abs(pose[1]-group['base']['pose'][1])>.1:raise ValueError('高度改变，请另建分组')
        if group and (meta['epoch'],meta['sequence'])==(group['base']['frame']['epoch'],group['base']['frame']['sequence']):
            raise ValueError('重复帧，请重新采集')
        frozen=dict(id=uuid.uuid4().hex,group=name,pose=pose,frame=meta,context=context(m),recorded_at=stamp())
        if not group:
            group=dict(method='manual_dot_grid',context=context(m),base=frozen,points=[],center_uv=None,samples=[],report=None,joint_report=None)
            store['groups'][name]=group
            save(m,store)
        elif empty_group(group):
            # 重复拍照或服务重启后，空分组没有需要保留的像素关联。
            # 有点、中心或轴响应时禁止替换，避免旧数据配上新图。
            group['base']=frozen
            save(m,store)
        panel.local_dot_frozen=frozen
        panel.advanced_image=cv2.imencode('.jpg',image)[1].tobytes()
        return dict(local_frame_id=frozen['id'],image_updated=True,group=name,pose=pose,
                    base_frame=frozen['id']==group['base']['id'],size=meta['size'])
    if not group:raise ValueError('先冻结点阵图，建立分组')
    if action=='fit':
        group['report']=fit_plane(group);group['joint_report']=None
        save(m,store);return group['report']
    if action=='joint_fit':
        if group['base']['pose'][0] is None:
            raise ValueError('前推坐标未知，只能做纸面映射，不能拟合轴响应')
        if not (group.get('report') or {}).get('passed'):raise ValueError('先通过点阵毫米映射验收')
        adapted=dict(reference=dict(pose=group['base']['pose'],uv=group['center_uv'],pixel_to_board=group['report']['pixel_to_board']),samples=group['samples'])
        group['joint_report']=fit(adapted);save(m,store);return group['joint_report']
    frozen=getattr(panel,'local_dot_frozen',None)
    if not frozen or data.get('frame_id')!=frozen['id'] or frozen['group']!=name or frozen['context']!=context(m):
        raise ValueError('冻结图已失效，请重新冻结；不要混用不同姿态的图')
    if action=='undo':
        if frozen['id']!=group['base']['id']:raise ValueError('只能在基准冻结图撤销选点')
        if group['points']:group['points'].pop()
        group['report']=None;group['joint_report']=None;save(m,store)
        return dict(group=name,points=group['points'],saved=True)
    uv=np.asarray(data.get('uv'),float)
    size=frozen['frame']['size']
    if uv.shape!=(2,) or not np.isfinite(uv).all() or any(not 0<=uv[i]<size[i] for i in range(2)):
        raise ValueError('先在图上点击目标点，或填写有效原图像素')
    if action in ('point','center','undo') and frozen['id']!=group['base']['id']:
        raise ValueError('纸面选点和中心须来自本组第一张基准图；新姿态只用于轴响应采样')
    if action=='point':
        xy=np.asarray(data.get('xy_mm'),float)
        if xy.shape!=(2,) or not np.isfinite(xy).all():raise ValueError('填写纸上标注的X、Y毫米坐标')
        for old in group['points']:
            if np.linalg.norm(uv-old['uv'])<2 or np.linalg.norm(xy-old['xy_mm'])<.01:
                raise ValueError('重复点：训练和验收不能使用同一点')
        group['points'].append(dict(uv=uv.tolist(),xy_mm=xy.tolist(),validation=data.get('validation') is True,recorded_at=stamp()))
        group['report']=None;group['joint_report']=None
    elif action=='center':
        if data.get('confirmed') is not True:raise ValueError('请确认选中点是真实夹持中心投影')
        group['center_uv']=uv.tolist();group['report']=None;group['samples']=[];group['joint_report']=None
    elif action=='undo':
        if group['points']:group['points'].pop()
        group['report']=None;group['joint_report']=None
    elif action=='sample':
        if group['base']['pose'][0] is None or frozen['pose'][0] is None:
            raise ValueError('前推坐标未知，只能做纸面映射，不能记录轴响应')
        if not group.get('report') or not group['report']['passed']:raise ValueError('先拟合并验收毫米映射')
        if data.get('confirmed') is not True:raise ValueError('确认选中的是基准夹持中心对应的同一个实体点')
        if any(np.max(np.abs(np.array(r['pose'])-frozen['pose']))<.2 for r in [group['base']]+group['samples']):
            raise ValueError('姿态重复，不能作为新样本')
        if any((r['frame']['epoch'],r['frame']['sequence'])==(frozen['frame']['epoch'],frozen['frame']['sequence']) for r in group['samples']):
            raise ValueError('重复帧')
        group['samples'].append(dict(uv=uv.tolist(),pose=frozen['pose'],frame=frozen['frame'],validation=data.get('validation') is True,recorded_at=stamp()))
        group['joint_report']=None
    else:raise ValueError('未知点阵操作')
    save(m,store)
    return dict(group=name,center_uv=group['center_uv'],points=group['points'],axis_sample_count=len(group['samples']),saved=True)
