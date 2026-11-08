"""逐帧检查连续性与非穿透，不以最终照片代替全程验证。"""
import json
import numpy as np
import dynamic_image_loop_sim as sim
from ring_contact_scene import gap


def main():
    out=sim.ROOT/'output/contact-scene-20261106'
    geometry=sim.online.Geometry(json.loads((out/'simulation-config.json').read_text()))
    reports=[]
    for row in json.loads((out/'results.json').read_text()):
        records=json.loads((out/row['case']/'trace.json').read_text())
        minimum=float('inf');jump_ratio=0.
        for previous,current in zip(records,records[1:]):
            dt=current['t']-previous['t']
            for a,b in zip(previous['objects'],current['objects']):
                # 地面切向速度104.72mm/s，抬升100mm/s；转接帧取两者路程之和。
                jump_ratio=max(jump_ratio,np.linalg.norm(np.array(b)-a)/(205*dt))
        for record in records:
            tool=geometry.tool(record['pose'])
            for center in record['objects']:
                minimum=min(minimum,gap(tool,record['ring_fraction'],np.array(center)))
        reports.append(dict(case=row['case'],minimum_gap_mm=minimum,
                            max_continuity_ratio=float(jump_ratio),
                            nonpenetration_pass=bool(minimum>=-1e-6),continuity_pass=bool(jump_ratio<=1+1e-6)))
    (out/'contact-audit.json').write_text(json.dumps(reports,indent=2),encoding='utf8')
    assert all(r['nonpenetration_pass'] and r['continuity_pass'] for r in reports),reports
    print('Contact/continuity audit passed:',len(reports))


if __name__=='__main__':main()
