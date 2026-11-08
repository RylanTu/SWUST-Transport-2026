"""历史实拍图检测对照；无已知真实圆心，不能据此报告毫米精度。"""
import json,time
import cv2
import numpy as np
import dynamic_image_loop_sim as sim
from recognition import material_top_circles,color_mask
from material_circle_fast import contour_first_top,target_circles


def main():
    output=sim.ROOT/'output/contour-tracking-study-20261106';output.mkdir(exist_ok=True)
    results=[]
    for folder in sorted((sim.ROOT/'output').glob('gripper-check-20261105*')):
        files=sorted(folder.glob('frame_*.png'))
        if not files:continue
        for path in (files[0],files[len(files)//2],files[-1]):
            frame=cv2.imdecode(np.fromfile(str(path),np.uint8),cv2.IMREAD_COLOR)
            frame=cv2.resize(frame,(384,288),interpolation=cv2.INTER_AREA)
            for color in ('1','2','3','4','5','6'):
                rows=[];elapsed=[]
                for detector in (material_top_circles,contour_first_top):
                    start=time.perf_counter();rows.append(target_circles(frame,color,detector,color_mask,36))
                    elapsed.append((time.perf_counter()-start)*1000)
                distances=[min((np.hypot(a['u']-b['u'],a['v']-b['v']) for b in rows[1]),default=None) for a in rows[0]]
                results.append(dict(file=str(path.relative_to(sim.ROOT)),color=color,old_count=len(rows[0]),new_count=len(rows[1]),nearest_delta_working_px=distances,old_ms=elapsed[0],new_ms=elapsed[1]))
    (output/'real_frame_comparison.json').write_text(json.dumps(results,indent=2),encoding='utf8')
    summary=dict(comparisons=len(results),old_detections=sum(r['old_count'] for r in results),new_detections=sum(r['new_count'] for r in results),changed_counts=sum(r['old_count']!=r['new_count'] for r in results),old_median_ms=float(np.median([r['old_ms'] for r in results])),new_median_ms=float(np.median([r['new_ms'] for r in results])))
    print(summary)
    (output/'real_summary.json').write_text(json.dumps(summary,indent=2),encoding='utf8')


if __name__=='__main__':main()
