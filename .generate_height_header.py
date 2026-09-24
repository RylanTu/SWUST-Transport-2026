import json
from pathlib import Path
from vision.height_grasp import header, calibrate
cfg=json.load(open('.jetson_calibration_workflow_latest.json',encoding='utf-8'))['height_grasp']
if not cfg: raise SystemExit('height_grasp missing')
out=Path('firmware/app/raw_height_config.h')
out.write_text(header(cfg),encoding='utf-8')
print(out, cfg['camera_height_mm'], cfg['push_min_mm'], cfg['push_max_mm'], cfg['yaw_center_deg'])
