"""离线运行入口；合成画面不打开相机/串口，不作为实车标定配置。"""
import inspect
import json
import time
from pathlib import Path
import numpy as np
import dynamic_image_loop_sim as sim


def main():
    output=sim.ROOT/'output/dynamic-latency-study-20261106'
    output.mkdir(parents=True,exist_ok=True)
    # 同一画面、同一检测规则，对比缓存去畸变前后的定位与耗时。
    namespace=dict(vars(sim.online))
    source=inspect.getsource(sim.online.detect).replace(
        'geometry.undistort(frame)','cv2.undistort(frame, geometry.k, geometry.distortion)')
    exec(source,namespace)
    baseline=namespace['detect']
    geometry=sim.online.Geometry(sim.simulation_config())
    scene=sim.Scene(sim.simulation_config(),0)
    benchmark=[]
    for push,lift,yaw in ((80,0,283.5),(80,40,283.5),(80,60,283.5),(80,0,293.5)):
        pose=[push,lift,yaw];frame=scene.render(pose)
        material=dict(sim.simulation_config()['materials']['1'],color='1')
        timings=[[],[]];points=[None,None]
        for repeat in range(8):
            for index,fn in enumerate((baseline,sim.online.detect)):
                begin=time.perf_counter();points[index]=fn(frame,geometry,pose,material)
                if repeat:timings[index].append((time.perf_counter()-begin)*1000)
        np.testing.assert_allclose(points[0],points[1],atol=.01)
        benchmark.append(dict(pose=pose,old_ms=float(np.median(timings[0])),new_ms=float(np.median(timings[1])),centers=len(points[1])))
    (output/'benchmark.json').write_text(json.dumps(benchmark,indent=2),encoding='utf8')
    print(benchmark,flush=True)
    sim.OUT=output
    results=[]
    for period in (6,10):
        for color in (1,2,6):
            results.append(sim.run_case(f'cw_{period}s_color{color}',period,-1,'indexed',color,
                lane=True,scan=True,arc=True,processing_seconds=.024))
    (output/'results.json').write_text(json.dumps(dict(cases=results,assumptions={
        'processing':'fixed 24ms processing delay; not measured end-to-end latency',
        'camera':'40ms delay; assumed hand-eye and actuator dynamics',
        'command':'20ms transport; execution quantized to 20ms simulation step',
        'yaw':'400deg/s, no extra servo lag; not validated hardware dynamics',
        'scope':'geometric capture only; no contact forces, full collision or sequential tray task'}),indent=2),encoding='utf8')
    rows=''.join('<tr><td>{case}</td><td>{result}</td><td>{end_seconds:.2f}s</td><td>{final_error_mm:.2f}mm</td><td><a href="{case}/replay.gif">回放</a></td></tr>'.format(**r) for r in results)
    (output/'report.html').write_text('''<!doctype html><meta charset="utf-8"><title>动态抓取延迟复核</title>
    <style>body{max-width:1000px;margin:40px auto;font:18px sans-serif;line-height:1.7}td,th{padding:12px;border-bottom:1px solid #ddd}</style>
    <h1>动态抓取：有限角速度与识别延迟</h1>
    <p>合成画面使用实际检测和视觉服务。400°/s角速度上限；40ms采集延迟、24ms处理延迟、20ms指令延迟。执行按20ms仿真步长量化。尚未模拟实际舵机负载滞后。</p>
    <table><tr><th>案例</th><th>结果</th><th>耗时</th><th>结束误差</th><th>画面</th></tr>'''+rows+'''</table>
    <p>结果包含失败，不以放宽误差或延长超时掩盖。单色案例不代表三件依次抓放整流程。盘心、手眼、夹口尺寸为仿真假设，未模拟摩擦和全机构碰撞。</p>
    <p>识别优化对照见<a href="benchmark.json">benchmark.json</a>：相同图像，仅替换去畸变实现，定位对照容差0.01mm；这些是本机耗时，不是Jetson端到端延迟。</p>''',encoding='utf8')


if __name__=='__main__':main()
