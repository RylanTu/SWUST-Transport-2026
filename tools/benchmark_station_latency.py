"""只读相机和离线计时，不连接主控串口。"""
import cv2,time,json,cProfile,pstats
from vision_capture import Cameras
from vision_targets import station_view
from station_ring import find_station_center
from held_station_profile import load_held_station
cfg=load_held_station(155.2,'held_station_manual_motion.json',allow_manual=True)
c=Cameras()
try:
 cap=c.ring((1920,1080));frames=[]
 for i in range(12):
  ok,f=cap.read()
  if ok and i>=8:frames.append(f.copy())
finally:c.close()
assert len(frames)==4
for i,f in enumerate(frames):cv2.imwrite('latency-frame-%d.png'%i,f)
views=[station_view(f,True,cfg['target'],cfg['camera']) for f in frames]
print('THREADS_DEFAULT',cv2.getNumThreads(),flush=True)
for threads in (cv2.getNumThreads(),1,2):
 cv2.setNumThreads(threads);prev=None;rows=[]
 for view in views:
  d={};t=time.monotonic();r=find_station_center(view,target=cfg['target'],previous=prev,diagnostics=d)
  rows.append(dict(ms=round((time.monotonic()-t)*1000,1),center=None if r is None else [r['u'],r['v']],diag=d))
  prev=r.get('circles') if r else None
 print('BENCH',threads,json.dumps(rows),flush=True)
cv2.setNumThreads(1)
pr=cProfile.Profile();pr.enable();find_station_center(views[0],target=cfg['target']);pr.disable();pstats.Stats(pr).sort_stats('cumtime').print_stats(18)
