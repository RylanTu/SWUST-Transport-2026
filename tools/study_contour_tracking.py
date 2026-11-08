"""识别与控制分别对照，输出真实图对比和六工况仿真。只访问本地文件。"""
import json
import time
from unittest.mock import patch
import numpy as np
import dynamic_image_loop_sim as sim


def main():
    folder=sim.ROOT/'output/contour-tracking-study-20261106';folder.mkdir(parents=True,exist_ok=True)
    original=sim.simulation_config
    old=sim.online.Geometry(original());config=original();config['contour_first']=True
    new=sim.online.Geometry(config);scene=sim.Scene(original(),0)
    rows=[]
    for pose in ([80,0,283.5],[80,40,283.5],[80,60,283.5],[80,0,293.5]):
        frame=scene.render(pose);material=dict(config['materials']['1'],color='1')
        times=[[],[]];points=[None,None]
        for n in range(8):
            for i,g in enumerate((old,new)):
                begin=time.perf_counter();points[i]=sim.online.detect(frame,g,pose,material)
                if n:times[i].append((time.perf_counter()-begin)*1000)
        rows.append(dict(pose=pose,old_ms=float(np.median(times[0])),new_ms=float(np.median(times[1])),old_points=[p.tolist() for p in points[0]],new_points=[p.tolist() for p in points[1]]))
    (folder/'detector_comparison.json').write_text(json.dumps(rows,indent=2),encoding='utf8');print(rows,flush=True)
    results=[]
    for variant in ('bounded','contour_bounded'):
        def settings():
            c=original();c['bounded_tool_prediction']=True;c['contour_first']=variant=='contour_bounded';return c
        sim.OUT=folder/variant;sim.OUT.mkdir(exist_ok=True)
        with patch.object(sim,'simulation_config',settings):
            for period in (6,10):
                for color in (1,2,6):
                    result=sim.run_case(f'cw_{period}s_color{color}',period,-1,'indexed',color,lane=True,scan=True,arc=True,processing_seconds=.024)
                    result['variant']=variant;results.append(result)
        (folder/'results.json').write_text(json.dumps(results,indent=2),encoding='utf8')


if __name__=='__main__':main()
