"""Offline benchmark on saved frames; never open a camera or send ready."""
import json
import inspect
from pathlib import Path
import sys
import time
from unittest.mock import patch
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'vision'))
import recognition as recognition
import material_circle_fast as fast

# Reproduce the old per-candidate full-frame masks for an honest baseline.
baseline_scope = dict(vars(recognition))
baseline_source = inspect.getsource(recognition.material_top_circles).replace(
    'margin=int(np.ceil(float(r)*1.2))+2', 'margin=max(gray.shape)')
exec(compile(baseline_source, '<old-full-frame-validation>', 'exec'), baseline_scope)
baseline_detector = baseline_scope['material_top_circles']

results = []
for path in sorted((ROOT/'vision/testdata').glob('*.jpg')):
    frame = cv2.imread(str(path))
    record = {'image':path.name}
    for mode in ('baseline', 'colour_search', 'tracking'):
        timings = []
        for _ in range(6):
            started = time.perf_counter()
            if mode == 'baseline':
                with patch.object(fast, 'refine_centers', side_effect=lambda f,r:r):
                    rows = baseline_detector(frame,None,hough_param2=15)
                rows = [row for row in rows if row['color']=='1']
            else:
                rows = fast.target_circles(frame,'1',recognition.material_top_circles,
                                           recognition.color_mask,previous=previous if mode=='tracking' else None)
            timings.append((time.perf_counter()-started)*1000)
        record[mode+'_ms'] = round(float(np.median(timings[1:])),2)
        record[mode+'_centers'] = [[round(row['u'],2),round(row['v'],2)] for row in rows]
        if mode == 'colour_search':
            previous = (rows[0]['u'],rows[0]['v']) if rows else None
    results.append(record)
print(json.dumps(results,indent=2))
