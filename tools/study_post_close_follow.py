"""并行下降对照：最高位实拍尺度锚定；离线图像闭环，不修改实车外参。

照片约77mm光学深度来自Ø30顶面和保存内参；180mm最高环中心及150mm顶面
仍为场景高度假设。因此相机偏移由两者推导，不能声称完整手眼已标定。
"""
import json
from unittest.mock import patch
import dynamic_image_loop_sim as sim


def anchored_config(original, depth):
    c=original()
    c['tool_from_camera'][2][3]=depth-(c['home_grip_z_mm']-150)
    if c['tool_from_camera'][2][3]<=0:raise ValueError('CAMERA HEIGHT')
    c['parallel_descent']=dict(validated=True,open_clear_radius_mm=32,material_envelope_radius_mm=15,margin_mm=2)
    c.update(bounded_tool_prediction=True,contour_first=True,pipelined_descent=True,
             target_orbit=dict(validated=True,center_xy_mm=[350,0],radius_mm=100),
             rolling_follow=dict(validated=True,period_seconds=.04,axis_rates=[250,100,400],minimum_dwell_seconds=.8))
    return c


def main():
    original=sim.simulation_config
    sim.OUT=sim.ROOT/'output/post-close-follow-20261106'
    sim.OUT.mkdir(parents=True,exist_ok=True)
    measured=json.loads((sim.ROOT/'output/ring-grasp-20261106/actual-image-scale.json').read_text())
    depth=measured['approx_optical_depth_mm']
    c=anchored_config(original,depth)
    (sim.OUT/'simulation-config.json').write_text(json.dumps(c,indent=2),encoding='utf8')
    rows=[]
    with patch.object(sim,'simulation_config',lambda:anchored_config(original,depth)):
        # 三色连续转、三色正常启停，以及闭合期间注入突启/突停。
        cases=[(color,False,1.,None) for color in (1,2,6)]
        cases += [(color,'indexed',1.,None) for color in (1,2,6)]
        cases += [(6,'indexed',d,None) for d in (.8,1.2,1.4)]
        cases += [(6,'indexed',1.,'start'),(6,False,1.,'stop')]
        for color,mode,dwell,event in cases:
            row=sim.run_case(f'c{color}_{mode}_dwell{dwell}_{event}',6,-1,mode,color,
                lane=True,scan=True,arc=True,processing_seconds=.024,scheduler_aware=True,
                dwell_seconds=dwell,ring_model=True,closure_event=event,post_close_follow_seconds=.6)
            rows.append(row)
            (sim.OUT/'results.json').write_text(json.dumps(rows,indent=2),encoding='utf8')


if __name__=='__main__':main()
