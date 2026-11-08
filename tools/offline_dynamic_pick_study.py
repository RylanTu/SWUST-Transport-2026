"""离线图像复测及随动抓取参数研究。没有串口、相机或电机入口。

这是带时延的简化极坐标执行器仿真，不是接触动力学或实车成功率验证。
真实图片仅验证检测，动态观测由针孔模型合成，两类证据分开输出。
"""
import json, math, sys, time
from pathlib import Path
from collections import deque
import numpy as np
import cv2

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'vision'))
from dynamic_grasp import Tracker, Limits
OUT=ROOT/'output/dynamic-pick-simulation-20261105'
OUT.mkdir(parents=True,exist_ok=True)

def image_checks():
    from recognition import material_top_circles,color_mask
    from material_circle_fast import target_circles
    supplied=Path('D:/聊天文件/微信/xwechat_files/wxid_1dpbeiucwjug22_2a10/temp/RWTemp/2026-11/9e20f478899dc29eb19741386f9343c8/c432b96140d576848412d434c79e9968.jpg')
    files=[supplied]
    for folder in sorted((ROOT/'output').glob('gripper-check-20261105*')):
        frames=sorted(folder.glob('frame_*.png'))
        if frames:files.extend([frames[0],frames[-1]])
    results=[]
    for file in files:
        frame=cv2.imdecode(np.fromfile(str(file),np.uint8),cv2.IMREAD_COLOR)
        if frame is None:raise ValueError(str(file))
        # 电话照片与夹爪图具有不同投影；只测试外观检测，不套用夹爪外参。
        width=640 if file==supplied else 384
        scale=width/frame.shape[1]
        small=cv2.resize(frame,(width,round(frame.shape[0]*scale)),interpolation=cv2.INTER_AREA)
        for color in ('1','2','3','4','5','6'):
            start=time.perf_counter()
            rows=target_circles(small,color,material_top_circles,color_mask,expected_radius=36)
            results.append(dict(file=str(file),color=color,working_size=list(small.shape[1::-1]),
                milliseconds=(time.perf_counter()-start)*1000,rows=rows))
    (OUT/'image-detection.json').write_text(json.dumps(results,indent=2,ensure_ascii=False),encoding='utf8')
    return results

def simulate(policy,period,latency,direction,phase,tau=.08,pause=False,drop=False,close_time=.06):
    """反馈使用随动相机像素和曝光时工具姿态还原；追踪器复用项目Tracker。
    未实测：基座到盘心350、工具零伸长170、相机焦距1000、执行器tau等。
    候选控制器不是现有在线控制器的逐行复现。
    """
    cfg=json.loads((ROOT/'vision/dynamic_pick_calibration.example.json').read_text(encoding='utf8'))
    limits=Limits(**cfg['limits']);tracker=Tracker(limits)
    rng=np.random.default_rng(23);dt=.01
    center=np.array([350.,0.]);radius=100.;omega=direction*2*math.pi/period
    q=np.array([250.,0.]);qd=np.zeros(2) # 实际径向长度、实际旋转角（弧度）
    z=100.;grasp_z=30.;phase_name='search';stable=0.;last_evidence=-99.
    queue=deque();history=[];closing=None;closed_error=None;first_seen=None
    search=[np.array([280.,-65.]),np.array([250.,0.]),np.array([280.,65.])]
    theta=phase;observations=0
    for k in range(2400):
        now=k*dt
        stopped=pause and 2<now%5<2.8
        theta+=0 if stopped else omega*dt
        target=center+radius*np.array([math.cos(theta),math.sin(theta)])
        xy=q[0]*np.array([math.cos(q[1]),math.sin(q[1])])
        vel=qd[0]*xy/q[0]+qd[1]*np.array([-xy[1],xy[0]])
        # 1280x960随动针孔视野，深度随下降改变；不假定整盘都可见。
        depth=180-(100-z);scale=1000/depth
        R=np.array([[math.cos(q[1]),-math.sin(q[1])],[math.sin(q[1]),math.cos(q[1])]])
        uv=(R.T@(target-xy))*scale
        visible=abs(uv[0])<640-15*scale and abs(uv[1])<480-15*scale
        if k%4==0 and visible and not(drop and 1.7<now%4<1.85):
            observed=xy+R@((uv+rng.normal(0,.6,2))/scale)
            queue.append((now+latency,now,observed))
        while queue and queue[0][0]<=now:
            _,stamp,point=queue.popleft()
            if tracker.observe('task-color',stamp,point,now):
                last_evidence=now;observations+=1
                if first_seen is None:first_seen=now
        ready=tracker.count>=3 and now-last_evidence<.12
        error=np.linalg.norm(target-xy)
        if closing is None:
            if ready:
                phase_name='follow'
                if policy=='pixel_p':
                    vcmd=8*(tracker.point-xy)
                elif policy=='circle_ff':
                    # 候选改进：盘心/半径已知的理想上界；不是从当前图片完成了几何标定。
                    radial=tracker.point-center
                    w=(radial[0]*tracker.velocity[1]-radial[1]*tracker.velocity[0])/radius**2
                    a=math.atan2(radial[1],radial[0])+w*(now-tracker.stamp)
                    predicted=center+radius*np.array([math.cos(a+.02*w),math.sin(a+.02*w)])
                    vcmd=radius*w*np.array([-math.sin(a+.08*w),math.cos(a+.08*w)])+8*(predicted-xy)
                else:
                    predicted=tracker.predict(now+.02)
                    vcmd=tracker.velocity+8*(predicted-xy)
                estimated_error=np.linalg.norm(tracker.predict(now)-xy)
                relative=np.linalg.norm(tracker.velocity-vel)
                stable=stable+dt if estimated_error<2 and relative<10 else 0
                if estimated_error<30:
                    floor=grasp_z if stable>=.08 else grasp_z+10
                    z=max(floor,z-100*dt);phase_name='descend'
                if z<=grasp_z+.1 and stable>=.08:
                    closing=now;phase_name='close'
            else:
                phase_name='search';stable=0;z=min(100,z+100*dt)
                if tracker.stamp is not None and now-tracker.stamp>.16:tracker.reset()
                vcmd=5*(search[int(now/.5)%3]-xy)
        if closing is not None:
            phase_name='close'
            if ready and policy=='circle_ff':
                radial=tracker.point-center
                w=(radial[0]*tracker.velocity[1]-radial[1]*tracker.velocity[0])/radius**2
                a=math.atan2(radial[1],radial[0])+w*(now-tracker.stamp)
                predicted=center+radius*np.array([math.cos(a+.02*w),math.sin(a+.02*w)])
                vcmd=radius*w*np.array([-math.sin(a+.08*w),math.cos(a+.08*w)])+8*(predicted-xy)
            elif ready and policy=='feedback_ff':
                vcmd=tracker.velocity+8*(tracker.predict(now+.02)-xy)
            if now-closing>=close_time:
                closed_error=float(error);phase_name='capture_gate' if error<=3 else 'miss_gate'
        # 扫掠近似：仅核对工具圆包络与其他两个物块；不替代连杆/指爪接触碰撞。
        neighbors=[center+radius*np.array([math.cos(theta+a),math.sin(theta+a)]) for a in (2*math.pi/3,4*math.pi/3)]
        clearance=min(np.linalg.norm(xy-n) for n in neighbors)-65 # 假设夹爪半径40+物料底半径25
        if k%5==0:history.append([round(now,3),*xy.tolist(),*target.tolist(),float(z),float(error),phase_name,float(clearance)])
        if closed_error is not None:break
        vcmd*=min(1,250/max(np.linalg.norm(vcmd),1e-9))
        command=np.array([vcmd@xy/q[0],(xy[0]*vcmd[1]-xy[1]*vcmd[0])/(q[0]**2)])
        command=np.clip(command,[-250,-math.radians(120)],[250,math.radians(120)])
        qd+=(command-qd)*min(1,dt/tau);q+=qd*dt
        q[0]=np.clip(q[0],195,360) # 假设零伸长170+源码允许前推25..190
        q[1]=np.clip(q[1],-math.radians(50),math.radians(50))
    return dict(policy=policy,period=period,latency_ms=latency*1000,direction=direction,phase=phase,
        tau=tau,pause=pause,drop=drop,close_seconds=close_time,observations=observations,
        first_seen=first_seen,time=now,close_error_mm=closed_error,
        gate_pass=closed_error is not None and closed_error<=3,
        low_clearance_mm=min((r[8] for r in history if r[5]<50),default=None),trace=history)

def main():
    images=image_checks();print('Image replay done',flush=True)
    runs=[]
    for policy in ('pixel_p','feedback_ff','circle_ff'):
        for period in (6,8,10):
            for latency in (.04,.08,.12):
                for direction in (-1,1):
                    for phase in (0,2*math.pi/3,4*math.pi/3):
                        runs.append(simulate(policy,period,latency,direction,phase))
        print(policy,'done',flush=True)
    for tau,pause,drop in ((.16,False,False),(.08,True,False),(.08,False,True)):
        runs.append(simulate('feedback_ff',6,.08,1,math.pi,tau,pause,drop))
    full=runs
    (OUT/'simulation-traces.json').write_text(json.dumps(full,separators=(',',':')),encoding='utf8')
    stats={}
    for policy in ('pixel_p','feedback_ff','circle_ff'):
        group=[r for r in runs if r['policy']==policy and r['tau']==.08 and not r['pause'] and not r['drop']]
        stats[policy]=dict(cases=len(group),gate_pass=sum(r['gate_pass'] for r in group),
            closed=sum(r['close_error_mm'] is not None for r in group))
    summaries=[{k:v for k,v in r.items() if k!='trace'} for r in runs]
    (OUT/'summary.json').write_text(json.dumps(dict(stats=stats,runs=summaries),indent=2),encoding='utf8')
    print(json.dumps(stats),flush=True)

if __name__=='__main__':main()
