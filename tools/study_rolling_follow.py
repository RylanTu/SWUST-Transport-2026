"""滚动短目标闭爪：只读本地素材，不连接设备。"""
import argparse
import json
from unittest.mock import patch
import dynamic_image_loop_sim as sim


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--all',action='store_true')
    parser.add_argument('--stress',action='store_true')
    parser.add_argument('--case')
    parser.add_argument('--restart-stress',action='store_true')
    args=parser.parse_args()
    original=sim.simulation_config
    def config():
        c=original()
        c.update(bounded_tool_prediction=True,contour_first=True,pipelined_descent=True,
                 target_orbit=dict(validated=True,center_xy_mm=[350,0],radius_mm=100),
                 rolling_follow=dict(validated=True,period_seconds=.04,axis_rates=[250,100,400],minimum_dwell_seconds=.8))
        return c
    sim.OUT=sim.ROOT/'output/restart-guard-20261106'
    sim.OUT.mkdir(parents=True,exist_ok=True)
    cases=[(6,1,False)]
    if args.all:cases=[(p,c,mode) for mode in (False,'indexed') for p in (6,10) for c in (1,2,6)]
    if args.case:cases=[row for row in cases if f'{row[0]}s_color{row[1]}_{row[2]}'==args.case]
    with patch.object(sim,'simulation_config',config):
        if args.restart_stress:
            rows=[sim.run_case(f'6s_color{c}_dwell{d}',6,-1,'indexed',c,lane=True,scan=True,arc=True,
                              processing_seconds=.024,scheduler_aware=True,dwell_seconds=d)
                  for d in (.8,1.2,1.4) for c in (1,6)]
        elif args.stress:
            rows=[sim.run_case(f'6s_angle{a}_processing{ms}',6,-1,False,1,lane=True,scan=True,arc=True,
                              processing_seconds=ms/1000,scheduler_aware=True,initial_angle_deg=a)
                  for a in (135,180,225) for ms in (16,24,32)]
        else:
            rows=[sim.run_case(f'{p}s_color{c}_{mode}',p,-1,mode,c,lane=True,scan=True,arc=True,
                          processing_seconds=.024,scheduler_aware=True) for p,c,mode in cases]
    (sim.OUT/('restart_stress.json' if args.restart_stress else 'single.json' if args.case else 'stress.json' if args.stress else 'all.json' if args.all else 'first.json')).write_text(json.dumps(rows,indent=2),encoding='utf8')


if __name__=='__main__':main()
