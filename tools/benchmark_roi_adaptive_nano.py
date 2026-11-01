import sys,json,time,uuid,statistics,contextlib,io,math
from pathlib import Path
import numpy as np,cv2
R=Path(__file__).resolve().parent;sys.path[:0]=[str(R/'stable/vision'),str(R/'remote'),str(R)]
import recognition as rec
import client as client_module
import lossless_gray_protocol as compact
from client import RemoteClient
client_module.encode=compact.encode
cv2.setNumThreads(1);tasks=json.loads((R/'tasks.json').read_text())['tasks'];manual=json.loads((R/'manual-references.json').read_text());props={r['id']:r['proposal'] for r in json.loads((R/'reference-proposals.json').read_text()) if r['proposal']};token=(R/'benchmark-token.txt').read_text().strip()
modes=['baseline','retry_full_zstd','adaptive_raw','adaptive_zstd'];clients={m:RemoteClient('http://192.168.137.1:18972',token,'cpu',timeout=20,max_age=20,compression='raw' if m in ('baseline','adaptive_raw') else 'gray-zstd1',joint_roi=m in ('baseline','retry_full_zstd'),native_local_limit=0,station_gray=True) for m in modes}
for c in clients.values():c.health()
# 验证Nano现有libzstd确实保留灰度原像素，不安装依赖。
a=np.arange(60*40*3,dtype=np.uint8).reshape(40,60,3);_,b=compact.decode(compact.encode({'task':'joint'},[a],compression='gray-zstd1',station_gray=True));assert np.array_equal(b[0][:,:,0],cv2.cvtColor(a,cv2.COLOR_BGR2GRAY))
print('NANO LIBZSTD LOSSLESS VERIFIED',flush=True);rows=[];out=R/'roi-adaptive-results.jsonl'
for ix,t in enumerate([t for t in tasks if t['kind']=='fine']):
 full=cv2.imread(t['full_remote']);fine=cv2.imread(t['remote'])
 for mode in (modes if ix%2==0 else modes[::-1]):
  times=[];outputs=[];metrics=[];diags=[]
  try:
   for _ in range(3):
    started=time.perf_counter()
    with contextlib.redirect_stdout(io.StringIO()):
     if mode in ('baseline','retry_full_zstd'):reply=clients[mode].infer('joint',[full,fine],{'lighting_retry':mode=='retry_full_zstd'})
     else:
      captured=time.monotonic();deadline=captured+20;frame_id=uuid.uuid4().hex;work=rec.working_frame(full);small=cv2.resize(fine,(640,360),interpolation=cv2.INTER_AREA);c=clients[mode]
      first=c.infer_one('joint_prepare',[work,small],dict(outer_first=True,lighting_retry=True,frame_id=frame_id),None,captured,deadline);plan=first['result'];replies=[first];reply=first
      for attempt in range(2):
       if plan is None:break
       left,top,w,h=plan['rect']
       if plan['frame_id']!=frame_id or not (0<=left<1920 and 0<=top<1080 and 0<w<=1920-left and 0<h<=1080-top):raise ValueError('ROI plan mismatch')
       reply=c.infer_one('joint_finish',[fine[top:top+h,left:left+w]],dict(plan_id=plan['plan_id'],frame_id=frame_id,outer_first=True),None,captured,deadline);replies.append(reply);plan=reply.get('next_plan')
      if plan is not None:raise ValueError('too many adaptive stages')
      for key in ('wire_bytes','encode_ms','roundtrip_ms','compute_ms'):reply[key]=sum(r.get(key,0) for r in replies)
      reply.setdefault('diagnostics',{})['request_count']=len(replies)
    times.append((time.perf_counter()-started)*1000);outputs.append(reply['result']);metrics.append({k:reply.get(k,0) for k in ('wire_bytes','encode_ms','roundtrip_ms','compute_ms')});diags.append(reply.get('diagnostics',{}))
   answer=outputs[-1];row=dict(id=t['id'],mode=mode,status='ok',median_ms=statistics.median(times),samples_ms=times,result=answer,metrics=metrics,diagnostics=diags[-1],stable=all(v==outputs[0] for v in outputs))
   if t['id'] in manual['fine_reviewed_ids']:
    truth=props[t['id']]['center'];error=math.hypot(answer['u']-truth[0],answer['v']-truth[1]) if answer else None;row.update(error_px=error,passed=bool(answer and error<=manual['fine_tolerance_px']))
  except Exception as exc:clients[mode].close();row=dict(id=t['id'],mode=mode,status='error',reason=type(exc).__name__+': '+str(exc));print('ERROR',row,flush=True)
  rows.append(row)
  with out.open('a') as f:f.write(json.dumps(row)+'\n')
 if ix%4==0:print('PROGRESS',ix+1,'/32',flush=True)
summary=[]
for mode in modes:
 rs=[r for r in rows if r['mode']==mode];ok=[r for r in rs if r['status']=='ok'];lab=[r for r in ok if 'passed' in r];errors=[r['error_px'] for r in lab if r.get('passed')]
 summary.append(dict(mode=mode,cases=len(rs),errors=len(rs)-len(ok),mean_ms=statistics.mean(r['median_ms'] for r in ok) if ok else None,p95_ms=float(np.percentile([r['median_ms'] for r in ok],95)) if ok else None,passed=sum(r['passed'] for r in lab),labeled=len(lab),outputs=sum(bool(r['result']) for r in ok),mean_error_px=statistics.mean(errors) if errors else None,max_error_px=max(errors) if errors else None,mean_wire_bytes=statistics.mean(statistics.mean(x['wire_bytes'] for x in r['metrics']) for r in ok) if ok else None,over_300=sum(r['median_ms']>300 for r in ok),stable=sum(r['stable'] for r in ok)))
report=dict(scope='Nano to PC actual direct hotspot Wi-Fi; saved corrected full frames and original native crop, three repeats; includes resize/copy/gray/encode/network/decode/fitting, no camera/disk/serial.',summary=summary);(R/'roi-adaptive-summary.json').write_text(json.dumps(report,indent=2));print('DONE',json.dumps(report),flush=True)
for c in clients.values():c.close()


