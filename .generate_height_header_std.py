import json
from pathlib import Path
c=json.load(open('.jetson_calibration_workflow_latest.json',encoding='utf-8'))['height_grasp']
keys=('camera_x_mm','camera_y_mm','camera_height_mm','target_height_mm','pivot_x_mm','pivot_y_mm','reach_offset_mm','reach_per_push','yaw_center_deg','yaw_sign','lift_zero_height_mm','lift_per_mm','push_min_mm','push_max_mm','yaw_min_deg','yaw_max_deg')
g='static const float raw_ground_h[9] = {'+','.join('%.9ef'%x for row in c['ground_h'] for x in row)+'};'
lines=['#ifndef RAW_HEIGHT_CONFIG_H','#define RAW_HEIGHT_CONFIG_H','#define RAW_HEIGHT_CALIBRATED 1',g]
for k in keys: lines.append('#define RH_%s %.9ef'%(k.upper(),c[k]))
lines.append('static const float raw_corner_uv[8] = {'+','.join('%.9ef'%x for row in c['corners_uv'] for x in row)+'};')
lines.append('#endif\n')
Path('firmware/app/raw_height_config.h').write_text('\n'.join(lines),encoding='utf-8')
print(c['camera_height_mm'],c['push_min_mm'],c['push_max_mm'],c['yaw_center_deg'])
