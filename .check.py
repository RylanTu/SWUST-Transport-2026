import json
from vision.height_grasp import calibrate,solve
c=calibrate(json.load(open('.jetson_calibration_workflow.json'))['height_grasp'])
for uv in [(320,240),(320,180),(320,300),(200,200),(450,150),(100,200),(500,300)]:
 try: print(uv,solve(c,*uv))
 except Exception as e: print(uv,e)
