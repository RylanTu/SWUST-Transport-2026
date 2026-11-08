"""新方案不停转压力测试，不使用盘的真实位置给检测器或控制器。"""
import json,argparse
from unittest.mock import patch
import dynamic_image_loop_sim as sim


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--plane',action='store_true');parser.add_argument('--scheduler-aware',action='store_true');parser.add_argument('--pipeline',action='store_true');parser.add_argument('--orbit',action='store_true')
    parser.add_argument('--indexed',action='store_true',help='三色、三个位置各暂停约1秒的回归工况')
    args=parser.parse_args()
    original=sim.simulation_config
    def config():
        c=original();c['bounded_tool_prediction']=True;c['contour_first']=True;c['plane_rectified']=args.plane;c['pipelined_descent']=args.pipeline
        if args.orbit:c['target_orbit']=dict(validated=True,center_xy_mm=[350,0],radius_mm=100)
        return c
    sim.OUT=sim.ROOT/'output/contour-tracking-study-20261106'/('plane' if args.plane else 'continuous')
    if args.scheduler_aware:sim.OUT=sim.OUT.with_name(sim.OUT.name+'-scheduler-aware')
    if args.pipeline:sim.OUT=sim.OUT.with_name(sim.OUT.name+'-pipeline')
    if args.orbit:sim.OUT=sim.OUT.with_name(sim.OUT.name+'-orbit')
    if args.indexed:sim.OUT=sim.OUT.with_name(sim.OUT.name+'-indexed')
    sim.OUT.mkdir(parents=True,exist_ok=True)
    with patch.object(sim,'simulation_config',config):
        rows=[sim.run_case(f'period_{p}s_color{color}',p,-1,'indexed' if args.indexed else False,color,lane=True,scan=True,arc=True,processing_seconds=.024,scheduler_aware=args.scheduler_aware) for p in (6,10) for color in ((1,2,6) if args.indexed else (1,))]
    (sim.OUT/'results.json').write_text(json.dumps(rows,indent=2),encoding='utf8')


if __name__=='__main__':main()

