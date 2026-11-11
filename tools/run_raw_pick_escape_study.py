"""运行参数范围研究并写JSON；只进行本地计算，不读取相机或连接设备。"""
import json
import math
from pathlib import Path
import numpy as np
from build_raw_pick_runtime import firmware_number
from raw_pick_escape_planner import EscapeModel,plan_return


def run(root):
    fw=(root/'firmware/app/robot_config.h').read_text(encoding='utf8')
    layout=json.loads((root/'output/two-camera-calibration-20261029/indexed_search.rule-trial.json').read_text(encoding='utf8'))
    poses=json.loads((root/'output/two-camera-calibration-20261029/arm_servo_positions.json').read_text(encoding='utf8'))
    yaw=next(r['yaw_deg'] for r in poses['records'] if r['name']=='放置位置')
    result=dict(runtime_changed=False,firmware_geometry=dict(
        base=firmware_number(fw,'RH_REACH_OFFSET_MM'),scale=firmware_number(fw,'RH_REACH_PER_PUSH')),
        assumptions=['工具/携带物块圆包络半径25mm，尚未覆盖完整支架和相机',
                     '其余物块包络半径25mm；余量5mm；位置误差界5mm；相位误差±3度',
                     '抓取相位至回收起动0.5秒是假设值，非本次实测',
                     '前推速度上界200mm/s是假设规划值；回转240度/s取现有回车限速',
                     '0/30/60度每秒为比较场景，30来自平均速度、60为压力测试，并非测得瞬时上界',
                     '只检查原料盘上两块；车载料盘、完整夹爪和沿途机身尚未建模'],scenarios=[])
    for omega in (0,30,60):
        m=EscapeModel(tuple(layout['rule_layout']['center_xy_mm']),result['firmware_geometry']['base'],
            result['firmware_geometry']['scale'],yaw,-firmware_number(fw,'RH_YAW_SIGN'),
            (firmware_number(fw,'RH_PUSH_MIN_MM'),firmware_number(fw,'RH_PUSH_MAX_MM')),
            (0,360),100,25,25,5,5,3,omega,200,240)
        records=[]
        for phase in range(360):
            a=math.radians(phase)
            xy=np.array(m.center)+100*np.array([math.cos(a),math.sin(a)])
            q=[(np.linalg.norm(xy)-m.base)/m.push_scale,
               m.yaw_zero+math.degrees(math.atan2(xy[1],xy[0]))/m.yaw_sign]
            reachable=bool(m.push_limits[0]<=q[0]<=m.push_limits[1] and 0<=q[1]<=360)
            r=plan_return(q,xy,.5,(55,155.2),m) if reachable else None
            row=dict(phase_deg=phase,reachable=reachable,route_found=r is not None)
            if r:
                row.update(seconds=float(r['curve'].seconds),gap_mm=r['clearance_lower_bound_mm'],
                           control=r['curve'].control.tolist())
            records.append(row)
        scenario=dict(speed_bound_deg_s=omega,total=360,reachable=sum(r['reachable'] for r in records),
                      found=sum(r['route_found'] for r in records),records=records)
        result['scenarios'].append(scenario)
        print(f"speed={omega}: reachable={scenario['reachable']}, routes={scenario['found']}",flush=True)
    path=root/'output/carry-smooth-20261111/phase-aware-return-study.json'
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    print(path)


if __name__=='__main__': run(Path(__file__).resolve().parents[1])
