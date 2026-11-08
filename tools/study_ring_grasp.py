"""实际半环尺寸、不同相机安装距离的图像闭环敏感性试验，无硬件入口。"""
import json
from unittest.mock import patch
import dynamic_image_loop_sim as sim
from ring_grasp_geometry import BAND_HEIGHT, closed_contact


def main():
    original=sim.simulation_config
    sim.OUT=sim.ROOT/'output/ring-grasp-20261106'
    sim.OUT.mkdir(parents=True,exist_ok=True)
    rows=[]
    for offset in (80,160):
        def config():
            c=original()
            # 80mm为实际图片尺度附近的敏感性场景，并非手眼标定结果。
            c['tool_from_camera'][2][3]=offset
            c.update(bounded_tool_prediction=True,contour_first=True,pipelined_descent=True,
                     target_orbit=dict(validated=True,center_xy_mm=[350,0],radius_mm=100),
                     rolling_follow=dict(validated=True,period_seconds=.04,
                                         axis_rates=[250,100,400],minimum_dwell_seconds=.8))
            return c
        with patch.object(sim,'simulation_config',config):
            for mode,dwell,color in ((False,1.,1),('indexed',1.,6),('indexed',1.2,6),('indexed',1.4,6)):
                row=sim.run_case(f'camera{offset}_{mode}_dwell{dwell}_c{color}',6,-1,mode,color,
                    lane=True,scan=True,arc=True,processing_seconds=.024,scheduler_aware=True,
                    dwell_seconds=dwell,ring_model=True)
                row['camera_offset_assumed_mm']=offset
                rows.append(row)
                (sim.OUT/'results.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
    heights=[dict(lower_edge_mm=z,**closed_contact([0,0],z+BAND_HEIGHT/2)) for z in (30,45,50,52,55,60)]
    (sim.OUT/'height_sweep.json').write_text(json.dumps(heights,indent=2),encoding='utf8')


if __name__=='__main__':main()
