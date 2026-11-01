import sys,os,json,time,statistics,contextlib,io,uuid,hashlib
from pathlib import Path
import cv2,numpy as np
R=Path(__file__).resolve().parent;sys.path[:0]=[str(R/'stable/vision'),str(R/'remote')]
import recognition as rec,station_ring as ring,vision_acceleration as accel
from client import RemoteClient
from protocol import encode
from joint_roi import JointROI
from raw_color_first import pending_circles
from material_center_calibration import candidate_region_is_full
cv2.setNumThreads(1);os.environ['SWUST_VISION_ACCEL']='cuda'
meta=json.loads((R/'tasks.json').read_text());tasks=meta['tasks'];manual=json.loads((R/'manual-references.json').read_text());proposals={r['id']:r['proposal'] for r in json.loads((R/'reference-proposals.json').read_text()) if r['proposal']}
cfg=json.loads((R/'calibration_workflow.json').read_text())['height_grasp'];matrix=np.asarray(cfg['camera_matrix']);dist=np.asarray(cfg['distortion']);rec.COLOR_CALIBRATION=rec.ColorCalibration(str(R/'color_calibration.json'))
selected=list(enumerate(tasks))
token=(R/'benchmark-token.txt').read_text().strip();wire=RemoteClient('http://192.168.137.1:18974',token,'gpu-optimized',timeout=40,max_age=40,compression='raw',native_local_limit=0,joint_roi=False);roi=RemoteClient('http://192.168.137.1:18974',token,'gpu-optimized',timeout=40,max_age=40,compression='raw',native_local_limit=0,joint_roi=True,station_gray=True)
health=wire.health();roi.health();print('HEALTH',json.dumps(health),flush=True)
# 各方案的首次建图/设备初始化不混入热运行；同一相机标定映射随后复用。
for _,t in selected:
 if t['shape'][:2]==[2464,3264] and t['kind']!='fine' and not t.get('corrected',False):
  raw=cv2.imread(t['remote']);ring.station_undistort(raw,matrix,dist);break
j=JointROI();out=R/'e2e-results.jsonl';out.write_text('');rows=[];modes=['nano_cpu','pc_all','pc_roi','pc_roi_retry']
def norm(obj):return json.loads(json.dumps(obj,default=lambda x:x.item() if isinstance(x,np.generic) else x.tolist()))
def request(task,frames,params):
 started=time.perf_counter();rid=uuid.uuid4().hex;packet=encode(dict(request_id=rid,task=task,backend='gpu-optimized',params=norm(params)),frames,compression='raw');encode_ms=(time.perf_counter()-started)*1000
 reply=wire.request('/infer',packet,time.monotonic()+40)
 if reply.get('request_id')!=rid:raise ValueError('wrong response id')
 reply.update(wire_bytes=len(packet),encode_ms=encode_ms);return reply
for ix,(case,t) in enumerate(selected):
 frame=cv2.imread(t['remote']);full=cv2.imread(t['full_remote']) if t['kind']=='fine' else None
 if frame is None or (t['kind']=='fine' and full is None):raise RuntimeError('missing image')
 active_modes=modes if t['kind']=='fine' else modes[:-1]
 for mode in (active_modes if ix%2==0 else active_modes[::-1]):
  samples=[];outputs=[];metrics=[];cuda0=accel._remapper.counts.copy()
  try:
   for repeat in range(3 if t['kind']=='fine' else 1):
    os.environ['SWUST_VISION_ACCEL']='cpu' if mode=='nano_cpu' else 'cuda';st=time.perf_counter();reply={}
    with contextlib.redirect_stdout(io.StringIO()):
     if mode=='pc_all':
      reply=request('scene',[full,frame] if t['kind']=='fine' else [frame],dict(kind=t['kind'],corrected=t.get('corrected',False),color=t.get('color')));result=reply['result']
     else:
      if t['kind']=='fine':view,fine=full,frame
      elif frame.shape[:2]==(2464,3264) and not t.get('corrected',False):view=ring.station_undistort(frame,matrix,dist)
      else:view=frame
      if t['kind']!='fine':view=rec.working_frame(view)
      if mode in ('nano_cpu','nano_cuda'):
       if t['kind']=='material':
        result=pending_circles(view,(t['color'],),rec.material_top_circles,rec.color_mask,36,None,None,0,{})
        result=[r for r in result if candidate_region_is_full(view,r,t['color'],rec.color_mask,{})]
       elif t['kind']=='fine':result=ring.station_joint_center(view,fine)
       else:result=ring.find_station_center(view)
      elif mode=='nano_coarse_pc_fine' and t['kind']=='station':result=ring.find_station_center(view)
      elif mode=='nano_coarse_pc_fine' and t['kind']=='fine':
       params={'frame_id':uuid.uuid4().hex};plan_result=j.prepare([rec.working_frame(view),cv2.resize(fine,(640,360),interpolation=cv2.INTER_AREA)],params,{})
       if plan_result is None:result=None
       else:
        plan=j.plans.pop(plan_result['plan_id']);small=plan.pop('view');left,top,width,height=plan['rect'];reply=request('roi_external',[fine[top:top+height,left:left+width],small],{'plan':plan});result=reply['result']
      elif t['kind']=='fine':reply=roi.infer('joint',[view,fine],{'roi_baseline':mode=='pc_roi'});result=reply['result']
      else:
       
       if t['kind']=='station':reply=roi.infer('station',[view],{});result=reply['result']
       else:reply=request('scene',[view],dict(kind=t['kind'],corrected=True,color=t.get('color')));result=reply['result']
    samples.append((time.perf_counter()-st)*1000);outputs.append(norm(result));metrics.append({k:reply.get(k,0) for k in ('wire_bytes','compute_ms','encode_ms','gpu_calls','roundtrip_ms')})
   result=outputs[-1];center=max(result,key=lambda r:r.get('quality',0)) if t['kind']=='material' and result else result if isinstance(result,dict) and result.get('kind','center')=='center' else None;truth=None;tol=None
   if t['kind']=='material' and t.get('expected') is not None:truth,tol=t['expected'],t['tolerance']
   elif t['kind']=='station' and t['id'] in manual['coarse']:truth,tol=manual['coarse'][t['id']]['center'],manual['coarse'][t['id']]['tolerance_px']
   elif t['id'] in manual['fine_reviewed_ids']:truth,tol=proposals[t['id']]['center'],manual['fine_tolerance_px']
   error=float(np.hypot(center['u']-truth[0],center['v']-truth[1])) if center and truth is not None and truth!='absent' else None
   row=dict(case=case,id=t['id'],kind=t['kind'],group=t['group'],reference=t.get('reference'),color=t.get('color'),mode=mode,status='ok',median_ms=statistics.median(samples),samples_ms=samples,result=result,center_output=bool(center),search_output=isinstance(result,dict) and result.get('kind')=='search',stable=all(v==outputs[0] for v in outputs),metrics=metrics,nano_cuda_calls=accel._remapper.counts['cuda']-cuda0['cuda'])
   if truth is not None:row.update(passed=not result if truth=='absent' else bool(center and error<=tol and (t['kind']!='material' or str(center.get('color'))==t['color'])),error_px=error)
  except Exception as exc:
   wire.close();roi.close();row=dict(case=case,id=t['id'],kind=t['kind'],mode=mode,status='error',reason=type(exc).__name__+': '+str(exc));print('ERROR',json.dumps(row),flush=True)
  rows.append(row)
  with out.open('a') as f:f.write(json.dumps(row)+'\n')
 if t['kind']!='fine':
  previous=next(r for r in reversed(rows) if r['id']==t['id'] and r['mode']=='pc_roi');alias=dict(previous,mode='pc_roi_retry',alias_of='pc_roi',measured=False);rows.append(alias)
  with out.open('a') as f:f.write(json.dumps(alias)+'\n')
 if ix%10==0:print('PROGRESS',ix+1,'/',len(selected),t['kind'],flush=True)
summary=[]
for kind in ('material','station','fine'):
 for mode in modes:
  rs=[r for r in rows if r['kind']==kind and r['mode']==mode];ok=[r for r in rs if r['status']=='ok'];lab=[r for r in ok if 'passed' in r and r.get('reference')!='user_selected_approximate'];times=sorted(r['median_ms'] for r in ok)
  summary.append(dict(kind=kind,mode=mode,cases=len(rs),errors=len(rs)-len(ok),mean_ms=statistics.mean(times) if times else None,p95_ms=float(np.percentile(times,95)) if times else None,passed=sum(r['passed'] for r in lab),labeled=len(lab),centers=sum(r['center_output'] for r in ok),over_300=sum(r['median_ms']>300 for r in ok),mean_wire_bytes=statistics.mean(statistics.mean(m['wire_bytes'] for m in r['metrics']) for r in ok) if ok else None,nano_cuda_calls=sum(r['nano_cuda_calls'] for r in ok)))
report=dict(scope='Actual hotspot Wi-Fi direct HTTP Nano->PC; 3 repeats, includes correction/resize/encoding/network/server compute, excludes disk/camera/serial. Historical still images, not real-time moving-object validation. 40s measurement budget, no fallback. All416 tasks; 1 repeat/material+coarse, 3/fine. Non-fine retry rows alias identical unchanged pipeline, not independent measurements.',threads=1,modes=modes,worker=health,summary=summary);(R/'e2e-summary.json').write_text(json.dumps(report,indent=2));wire.close();roi.close();print('DONE',json.dumps(report),flush=True)
