"""三停位图像闭环仿真；纯离线，不连接硬件，不输出实车标定。"""
import contextlib
import io
import json
from pathlib import Path
import dynamic_image_loop_sim as sim


def main():
    sim.OUT=Path(__file__).resolve().parents[1]/'output/indexed-stop-pick-20261109'
    results=[]
    cases=[(f'c{c}_d{d}_phase{a}',dict(color=c,dwell_seconds=d,initial_angle_deg=a,pause='indexed',seconds=16))
           for c,d,a in [(1,2,180),(2,2,180),(6,2,180),(1,1,180),(2,1,180),(6,1,180),(1,2,183),(6,2,177)]]
    cases += [('continuous_no_close',dict(color=1,dwell_seconds=2,pause=False,seconds=6)),
              ('restart_during_close',dict(color=1,dwell_seconds=2,pause='indexed',seconds=8,closure_event='start'))]
    for name,options in cases:
        with contextlib.redirect_stdout(io.StringIO()):
            result=sim.run_case(name,6,direction=-1,ring_model=True,contact_mode=True,indexed=True,
                                processing_seconds=.012,scheduler_aware=True,**options)
        results.append(result)
        print(name,result['result'],result['end_seconds'],flush=True)
        (sim.OUT/'all-results.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf8')
    assert all(r['result']=='contact_rule_lifted' for r in results[:8])
    assert results[8]['action_counts']['2']==0
    # 突启测试保留实际失败，不将接触后的恢复当成成功夹持。


if __name__=='__main__':main()
