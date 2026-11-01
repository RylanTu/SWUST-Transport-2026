"""Nano实际扫码链路回放：Nano CPU、电脑CPU、电脑失败CUDA增强；不接硬件。"""
import sys,json,time,statistics,contextlib,io
from pathlib import Path
import cv2,numpy as np
R=Path(__file__).resolve().parent;sys.path[:0]=[str(R/'stable/vision'),str(R/'remote')]
from qr_acceleration import QRDecoder
from client import RemoteClient
import station_ring as ring
cv2.setNumThreads(1);cases=json.loads((R/'qr-manifest.json').read_text())['cases'];token=(R/'benchmark-token.txt').read_text().strip();client=RemoteClient('http://192.168.137.1:18974',token,'gpu-optimized',timeout=40,max_age=40,compression='raw',qr_gray=True);client.health();decoder=QRDecoder(False);rows=[]
for index,case in enumerate(cases):
 image=cv2.imread(case['jetson_image'])
 if image is None:raise RuntimeError('Missing '+case['id'])
 modes=['nano_cpu','pc_cpu','pc_cuda_retry'];modes=modes if index%2==0 else modes[::-1]
 for mode in modes:
  start=time.perf_counter();metrics={}
  try:
   with contextlib.redirect_stdout(io.StringIO()):
    if mode=='nano_cpu':answer,info=decoder.decode(image,'cpu')
    else:
     reply=client.infer('qr',[image],{'qr_mode':'cpu' if mode=='pc_cpu' else 'cuda-retry'});answer=reply['result'];info=reply['diagnostics'];metrics={k:reply.get(k) for k in ('compute_ms','encode_ms','roundtrip_ms','wire_bytes')}
   row=dict(id=case['id'],mode=mode,status='ok',total_ms=(time.perf_counter()-start)*1000,expected=case['expected'],actual=answer['value'] if answer else None,metrics=metrics,diagnostics=info);row['passed']=row['actual']==row['expected']
  except Exception as exc:row=dict(id=case['id'],mode=mode,status='error',reason=type(exc).__name__+': '+str(exc))
  rows.append(row)
 if index%30==0:print('QR PROGRESS',index+1,'/',len(cases),flush=True)
summary=[]
for mode in ('nano_cpu','pc_cpu','pc_cuda_retry'):
 a=[r for r in rows if r['mode']==mode];ok=[r for r in a if r['status']=='ok'];times=[r['total_ms'] for r in ok];summary.append(dict(mode=mode,cases=len(a),errors=len(a)-len(ok),passed=sum(r['passed'] for r in ok),mean_ms=statistics.mean(times),p95_ms=float(np.percentile(times,95))))
(R/'e2e-qr-results.json').write_text(json.dumps(dict(summary=summary,rows=rows),indent=2));print('QR DONE',json.dumps(summary),flush=True);client.close()
patches=[]
for path in ('/home/rylantu/vision/.field-20261010/testdata/station_laminate_native_crop.jpg','/home/rylantu/vision/.field-20261010/testdata/station_glare_native_crop.jpg'):
 image=cv2.imread(path);samples=[]
 for _ in range(3):
  start=time.perf_counter();answer,accepted=ring.refine_ring_center(image,(400,400,284.15));samples.append((time.perf_counter()-start)*1000)
 patches.append(dict(path=path,median_ms=statistics.median(samples),accepted=bool(accepted),center=list(answer)))
(R/'e2e-patches.json').write_text(json.dumps(patches,indent=2));print('PATCHES DONE',flush=True)
