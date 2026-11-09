"""统一标定工作流。机械实测、单次试抓及槽位记录均保存来源和上下文。
不修改比赛源码；导出C参数需人工审阅后编译烧录。
"""
import copy
import json
import math
from motion_calibration import digest
from motion_calibration_panel import stable_pose
from placement_calibration import defaults, pose as checked_pose, header, GROUPS


def context(model):
    e = copy.deepcopy(model.data['evidence'])
    e.pop('capture_trials', None)
    return digest(dict(indexed_stops=model.data.get('workflow',{}).get('indexed_stops',{}), settings=model.data['settings'], lenses=model.lenses.data,
                       hand=model.data['hand'], evidence=e))


def state(model):
    w = model.data.setdefault('workflow', dict(mechanical=[], trials=[], placements=None))
    if w['placements'] is None:
        w['placements'] = defaults()
        w['placements']['tray']['confirmed'] = False
        for group in GROUPS:
            for row in w['placements'][group]: row['confirmed'] = False
    return w


def placement_context(model):
    # 标准停车姿态或三圆镜头变化后，原槽位与车体的几何关系也需重验。
    return digest(dict(settings=model.data['settings'], reference=model.data['reference'],
                       lens=model.lenses.profile('station')))


def mechanical_ready(model):
    rows = [r for r in state(model)['mechanical'] if r['geometry'] == digest(model.data['settings'])]
    if len(rows) < 3:
        return False
    values = [r['pose'] for r in rows]
    return all(max(v[i] for v in values)-min(v[i] for v in values)>=span
               for i,span in enumerate((20,20,15)))


def require_mechanical(model):
    if not mechanical_ready(model):
        raise ValueError('先完成机械基准与行程实测：至少3姿态，推/降跨度各20mm、回转15°')


def execute(panel, action, data):
    m = panel.advanced
    w = state(m)
    if action in ('indexed_record','indexed_verify'):
        require_mechanical(m)
        from indexed_pick_calibration import record
        return record(m, stable_pose(panel), data['slot'], action=='indexed_verify',
                      data.get('confirmed'), data.get('note',''))
    if action == 'indexed_check':
        require_mechanical(m)
        return m.dynamic_config(trial=True, indexed=True)['indexed_search']
    if action == 'servo_record':
        name=str(data.get('name','')).strip()
        if not name or len(name)>80: raise ValueError('填写角度用途名称')
        p=panel.motion('servo_query',0,False)
        if not p.get('servo_installation') or p.get('uncertain'): raise ValueError('回转读回未确认')
        row=dict(name=name,yaw_deg=p['yaw_deg'],pwm_us=p['pwm_us'],source='PWM输出，机械位置须人工核实')
        rows=[r for r in w.get('servo_records',[]) if r['name']!=name]+[row]
        w['servo_records']=rows;m.save()
        m.path.with_name('arm_servo_positions.json').write_text(json.dumps(dict(applied_to_firmware=False,records=rows),ensure_ascii=False,indent=2),encoding='utf8')
        return row
    if action == 'baseline':
        if data.get('confirmed') is not True: raise ValueError('确认实测基准及机构停稳')
        raw,_=panel.remote('/baseline',dict(push=data['push'],lift=data['lift'],confirmed=True))
        result=json.loads(raw)
        # 基准重建会改变后续姿态解释，旧机械核验和试抓记录不能继续验收。
        w['mechanical']=[]; w['trials']=[]; w['tray_checked']={}
        w['indexed_stops']={}
        w['placements']=None; w['placement_contexts']={}; state(m)
        w.pop('tray_pickup',None); w.pop('tray_dropoff',None)
        m.data['hand']=[];m.data['held']=[];m.data['reference']=None
        m.invalidate();m.save()
        with panel.lock: panel.state['pose']=result
        return result
    if action == 'held_align':
        require_mechanical(m)
        if data.get('confirmed') is not True: raise ValueError('确认持料姿态及底盘局部修正空间')
        from motion_calibration_panel import frame
        from station_ring import find_station_center
        import cv2
        import numpy as np
        report=m.fit_held()
        if not report['passed']: raise ValueError('先通过持料三圆独立验收')
        ref=m.data['reference']
        _,k,d=m.lens('station')
        total=0
        for iteration in range(6):
            before=stable_pose(panel)
            if abs(before['yaw_deg']-ref['yaw'])>.3 or abs((before['imu_yaw_deg']-ref['imu']+180)%360-180)>.3:
                raise ValueError('保持标定回转角和IMU航向；此流程不会视觉转角')
            samples=[]; ids=set()
            for _ in range(5):
                image,meta=frame(panel,'station')
                identity=(meta['epoch'],meta['sequence'])
                if identity in ids: raise ValueError('三圆重复帧')
                ids.add(identity)
                result=find_station_center(cv2.undistort(image,k,d),native_refine=True)
                if not result or result.get('kind','center')!='center' or len(result['circles'])!=3:
                    raise ValueError('需要完整三圆，保持当前位置')
                samples.append([result['u'],result['v']])
            after=stable_pose(panel)
            if abs(after['yaw_deg']-before['yaw_deg'])>.1 or abs((after['imu_yaw_deg']-before['imu_yaw_deg']+180)%360-180)>.1 or np.max(np.ptp(samples,axis=0))>.5:
                raise ValueError('三圆或姿态未停稳')
            correction=np.asarray(report['mapping']).dot(np.median(samples,axis=0)-ref['center'])
            # 标定面板只在实测覆盖的局部范围修正，不执行寻路或远距离搜索。
            coverage=np.max(np.abs([r['mm'] for r in m.data['held']]),axis=0)
            if np.any(np.abs(correction)>coverage+2): raise ValueError('超出已测三圆修正范围，先人工摆近')
            if np.linalg.norm(correction)<=2: return dict(aligned=True,residual_mm=correction.tolist())
            axis=int(np.argmax(np.abs(correction)))
            step=int(round(float(np.clip(correction[axis],-20,20))))
            total+=abs(step)
            if total>100: raise ValueError('局部对位累计动作超限，检查映射方向')
            panel.motion(('forward','lateral')[axis],step,True)
        raise ValueError('局部对位未收敛，保持现场供检查')
    if action == 'mechanical_sample':
        if data.get('confirmed') is not True:
            raise ValueError('确认已用尺和角度基准测量，不以软件读数代替')
        p = stable_pose(panel)
        measured = data['measured']
        if not isinstance(measured,list) or len(measured)!=3 or any(isinstance(v,bool) or not isinstance(v,(float,int)) or not math.isfinite(v) for v in measured):
            raise ValueError('填写实测夹持半径、夹持高度、相对基座X方向角')
        s = m.data['settings']
        expected = [s['base_radius_mm']+p['push_mm'], s['home_grip_z_mm']-p['lift_mm'],
                    (p['yaw_deg']-s['yaw_zero_deg'])*s['yaw_sign']]
        errors = [measured[i]-expected[i] for i in range(3)]
        errors[2] = (errors[2]+180)%360-180
        if any(abs(v)>limit for v,limit in zip(errors,(2,2,.5))):
            raise ValueError('机械实测与几何不符（半径/高度2mm、角度0.5°）；先修正零位或安装')
        row = dict(geometry=digest(s), pose=[p[k] for k in ('push_mm','lift_mm','yaw_deg')], measured=measured, errors=errors)
        w['mechanical'].append(row); m.save()
        return dict(sample=row, ready=mechanical_ready(m))
    if action == 'mechanical_reset':
        w['mechanical']=[]; w['trials']=[]
        w['indexed_stops']={}
        w.pop('tray_pickup',None); w.pop('tray_dropoff',None); w['tray_checked']={}
        for group in GROUPS:
            for r in w['placements'][group]: r['confirmed']=False
        w['placements']['tray']['confirmed']=False
        m.invalidate(); m.save(); return dict(reset=True)
    if action == 'trial_start':
        require_mechanical(m)
        if data.get('confirmed') is not True or data.get('condition') not in ('moving','stopped'):
            raise ValueError('确认底盘停稳、空爪及单次试抓空间，并选择转动或停止工况')
        config=m.dynamic_config(trial=True, indexed=True)
        raw,_=panel.remote('/trial',dict(config=config,color=data['color'],confirmed=True))
        result=json.loads(raw)
        row=dict(context=context(m), condition=data['condition'], result=result, success=None)
        w['trials'].append(row); m.save()
        return row
    if action == 'trial_result':
        rows=[r for r in w['trials'] if r['result']['trial_id']==data.get('trial_id')]
        if len(rows)!=1 or rows[0]['context']!=context(m):
            raise ValueError('试验记录不存在或标定参数已经改变')
        row=rows[0]
        if row.get('success') is not None: raise ValueError('已确认的试验记录不可覆盖，请新建试验')
        if not isinstance(data.get('success'),bool) or not str(data.get('record','')).strip():
            raise ValueError('填写实物结果与视频/日志编号')
        if data['success'] and row['result']['outcome']!='awaiting_confirmation':
            raise ValueError('主控未确认试抓完成，不能计成功')
        row.update(success=data['success'],record=data['record'])
        # 失败历史保留；正式验收取最后连续10次成功，不能删除失败来虚增成功率。
        recent=[]
        for r in reversed(w['trials']):
            if r['context']!=context(m) or r.get('success') is not True: break
            recent.append(dict(condition=r['condition'],success=True,record=r['record']))
            if len(recent)==10: break
        m.data['evidence']['capture_trials']=recent
        m.invalidate(); m.save(); return dict(record=row, consecutive_successes=len(recent))
    if action == 'placement_move':
        require_mechanical(m)
        if data.get('confirmed') is not True: raise ValueError('确认本次携料路径')
        raw,_=panel.remote('/pose',dict(target=data['target'],confirmed=True))
        p=json.loads(raw)
        with panel.lock: panel.state['pose']=p
        return p
    if action == 'placement_save':
        require_mechanical(m)
        if data.get('confirmed') is not True: raise ValueError('先实际试放或试取，再确认保存')
        p=stable_pose(panel)
        group,slot=data['group'],data['slot']
        if group not in (*GROUPS,'tray') or isinstance(slot,bool) or slot not in (1,2,3):
            raise ValueError('工位/槽位无效')
        row=checked_pose(p['push_mm'],int(p['lift_mm']),p['yaw_deg'],True)
        if group=='tray':
            phase=data.get('phase')
            if phase not in ('pickup','dropoff'): raise ValueError('选择料盘取料或放料高度')
            previous=w.get('tray_pickup') or w.get('tray_dropoff')
            if previous and (abs(previous['push_mm']-row['push_mm'])>.2 or abs(previous['yaw_actual_deg']-row['yaw_actual_deg'])>.3):
                raise ValueError('料盘取放须使用同一推杆位置和回转角')
            if w.get('tray_geometry')!=digest(m.data['settings']):
                w['tray_checked']={}
            w['tray_geometry']=digest(m.data['settings'])
            w['tray_'+phase]=row
            tray=w['placements']['tray']
            tray.update(push_mm=row['push_mm'],yaw_actual_deg=row['yaw_actual_deg'])
            tray[phase+'_lift_mm']=row['lift_mm']
            w.setdefault('tray_checked',{})[phase+str(slot)]=digest(m.data['settings'])
            tray['confirmed']=all(w['tray_checked'].get(phase+str(i))==digest(m.data['settings']) for phase in ('pickup','dropoff') for i in (1,2,3))
        else: w['placements'][group][slot-1]=row
        w.setdefault('placement_contexts',{})[group+str(slot)]=placement_context(m)
        m.save(); return w['placements']
    if action == 'placement_export':
        require_mechanical(m)
        all_rows=[w['placements']['tray']]+[r for g in GROUPS for r in w['placements'][g]]
        if not all(r['confirmed'] for r in all_rows): raise ValueError('料盘及四组槽位尚未全部实测确认')
        keys=[g+str(i) for g in GROUPS for i in (1,2,3)]
        if w.get('tray_geometry')!=digest(m.data['settings']): raise ValueError('料盘几何已改变，须重测')
        if any(w.get('placement_contexts',{}).get(k)!=placement_context(m) for k in keys):
            raise ValueError('机械几何改变后须重测槽位')
        code=header(w['placements'])
        m.path.with_name('placement_parameters.c').write_text(code,encoding='utf8')
        m.path.with_name('placement_calibration.json').write_text(json.dumps(w['placements'],ensure_ascii=False,indent=2),encoding='utf8')
        return dict(filename='placement_parameters.c', code=code, applied_to_firmware=False)
    raise ValueError('未知工作流操作')
