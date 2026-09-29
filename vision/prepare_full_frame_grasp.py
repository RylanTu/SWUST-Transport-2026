"""Prepare a full-frame grasp config from today's plane and an existing MCU header.

This is read-only. POST the generated JSON through the calibration web API only
after checking the reported change from the old ground mapping.
"""
import argparse
import json
import re
import numpy as np
from calibration_workflow import Workflow
from height_grasp import calibrate, fine_grid_plan
from plane_calibration import project


def old_header_values(path):
    source=path.read_text(encoding='utf-8')
    names=('camera_x_mm','camera_y_mm','camera_height_mm','target_height_mm',
           'pivot_x_mm','pivot_y_mm','reach_offset_mm','reach_per_push',
           'yaw_center_deg','yaw_sign','grasp_lift_mm','push_min_mm',
           'push_max_mm','yaw_min_deg','yaw_max_deg')
    values={}
    for name in names:
        match=re.search(r'^#define RH_'+name.upper()+r'\s+([-+\d.eE]+)f\s*$',source,re.M)
        if not match:
            raise ValueError('旧主控配置缺少 '+name)
        values[name]=float(match.group(1))
    match=re.search(r'raw_ground_h\[9\]\s*=\s*\{([^}]+)\}',source)
    if not match:
        raise ValueError('旧主控配置缺少地面矩阵')
    old_h=np.array([float(v.strip().rstrip('f')) for v in match.group(1).split(',')]).reshape(3,3)
    return values,old_h


def prepare(workflow_path,header_path):
    workflow=Workflow(workflow_path)
    with workflow.lock:
        h,pixels,corners=workflow._measured_grasp_map()
        state=workflow.snapshot()
    values,old_h=old_header_values(header_path)
    sample_uv=np.array([[p['u'],p['v']] for p in state['points']],dtype=float)
    delta=np.linalg.norm(project(h,sample_uv)-project(old_h,sample_uv),axis=1)
    config=dict(values,corners_uv=pixels.tolist(),corners_xy_mm=corners.tolist(),
                ground_h=h.tolist(),sampled_pixel_hull=state['plane']['sampled_pixel_hull'],
                full_frame_fit=True,mapping_source='measured_plane',
                pixel_input='undistorted',camera_matrix=state['lens']['matrix'],
                distortion=state['lens']['distortion'],raw_object_height_mm=140)
    return calibrate(config),dict(point_count=len(sample_uv),
                                  old_to_new_rms_mm=float(np.sqrt(np.mean(delta**2))),
                                  old_to_new_max_mm=float(delta.max()),
                                  independent_check_max_mm=state['plane']['metrics']['check']['max_mm'])


def main():
    from pathlib import Path
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('workflow',type=Path)
    parser.add_argument('old_header',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    config,metrics=prepare(args.workflow,args.old_header)
    plan=fine_grid_plan(config,140,input_undistorted=True)
    metrics['mechanically_reachable_grid_cells']=plan['reachable']
    metrics['grid_cells']=plan['total']
    args.output.write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(metrics,ensure_ascii=False))


if __name__=='__main__':
    main()
