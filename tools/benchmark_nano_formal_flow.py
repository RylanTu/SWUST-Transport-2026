"""按正式分工在Nano执行物块筛选/区域验证，电脑只计算检测；粗定位真实RPC。"""
import sys,os,json,time,statistics,contextlib,io
from pathlib import Path
import cv2,numpy as np
R=Path(__file__).resolve().parent;sys.path[:0]=[str(R/'stable/vision'),str(R/'remote')]
import recognition as rec,station_ring as ring
from client import RemoteClient
from raw_color_first import pending_circles
from material_center_calibration import candidate_region_is_full
cv2.setNumThreads(4);os.environ['SWUST_VISION_ACCEL']='cuda';tasks=[t for t in json.loads((R/'tasks.json').read_text())['tasks'] if t['kind']!='fine'];manual=json.loads((R/'manual-references.json').read_text());cfg=json.loads((R/'calibration_workflow.json').read_text())['height_grasp'];matrix=np.asarray(cfg['camera_matrix']);dist=np.asarray(cfg['distortion']);rec.COLOR_CALIBRATION=rec.ColorCalibration(str(R/'color_calibration.json'));token=(R/'benchmark-token.txt').read_text().strip();c=RemoteClient('http://192.168.137.1:18974',token,'gpu-optimized',timeout=40,max_age=40,compression='raw',joint_roi=True,station_gray=True);c.health()
first=next(t for t in tasks if t['shape'][:2]==[2464,3264] and not t.get('corrected',False));ring.station_undistort(cv2.imread(first['remote']),matrix,dist);rows=[]
for ix,t in enumerate(tasks):
 image=cv2.imread(t['remote']);replies=[];start=time.perf_counter()
 try:
  with contextlib.redirect_stdout(io.StringIO()):
   view=ring.station_undistort(image,matrix,dist) if image.shape[:2]==(2464,3264) and not t.get('corrected',False) else image
   view=rec.working_frame(view);prepared=time.perf_counter()
   if t['kind']=='material':
    def detector(frame,radius=36,**params):
     reply=c.infer('material',[frame],dict(params,expected_radius=radius),rec.COLOR_CALIBRATION.saved);replies.append(reply);return reply['result']
    result=pending_circles(view,(t['color'],),detector,rec.color_mask,36,None,None,0,{})
    result=[r for r in result if candidate_region_is_full(view,r,t['color'],rec.color_mask,{})]
   else:
    reply=c.infer('station',[view],{},rec.COLOR_CALIBRATION.saved);replies.append(reply);result=reply['result']
  row=dict(id=t['id'],kind=t['kind'],reference=t.get('reference'),status='ok',total_ms=(time.perf_counter()-start)*1000,preprocess_ms=(prepared-start)*1000,result=result,requests=len(replies),wire_bytes=sum(r.get('wire_bytes',0) for r in replies),compute_ms=sum(r.get('compute_ms',0) for r in replies))
  truth,tolerance=None,None
  if t['kind']=='material' and t.get('expected') is not None:truth,tolerance=t['expected'],t['tolerance']
  elif t['id'] in manual['coarse']:truth,tolerance=manual['coarse'][t['id']]['center'],manual['coarse'][t['id']]['tolerance_px']
  center=max(result,key=lambda r:r.get('quality',0)) if t['kind']=='material' and result else result if isinstance(result,dict) and result.get('kind','center')=='center' else None
  if truth is not None:
   error=float(np.hypot(center['u']-truth[0],center['v']-truth[1])) if center and truth!='absent' else None;row.update(error_px=error,passed=not result if truth=='absent' else bool(center and error<=tolerance and (t['kind']!='material' or str(center.get('color'))==t['color'])))
 except Exception as exc:c.close();row=dict(id=t['id'],kind=t['kind'],status='error',reason=type(exc).__name__+': '+str(exc));print('ERROR',row,flush=True)
 rows.append(row)
 if ix%40==0:print('FORMAL FLOW',ix+1,'/',len(tasks),flush=True)
summary=[]
for kind in ('material','station'):
 a=[r for r in rows if r['kind']==kind];ok=[r for r in a if r['status']=='ok'];lab=[r for r in ok if 'passed'in r and r.get('reference')!='user_selected_approximate'];ts=[r['total_ms'] for r in ok];summary.append(dict(kind=kind,cases=len(a),errors=len(a)-len(ok),mean_ms=statistics.mean(ts),p95_ms=float(np.percentile(ts,95)),passed=sum(r['passed'] for r in lab),labeled=len(lab),over_300=sum(t>300 for t in ts),requests=sum(r['requests'] for r in ok)))
(R/'e2e-formal-flow.json').write_text(json.dumps(dict(summary=summary,rows=rows),indent=2));print('FORMAL FLOW DONE',json.dumps(summary),flush=True);c.close()
