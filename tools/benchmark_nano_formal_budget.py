"""Nano正式4线程参数：原像素ROI回放和300ms帧龄限制验证。"""
import sys,json,time,statistics,contextlib,io
from pathlib import Path
import cv2,numpy as np
R=Path(__file__).resolve().parent;sys.path[:0]=[str(R/'stable/vision'),str(R/'remote')]
from client import RemoteClient
cv2.setNumThreads(4);tasks=[t for t in json.loads((R/'tasks.json').read_text())['tasks'] if t['kind']=='fine'];manual=json.loads((R/'manual-references.json').read_text());proposals={r['id']:r['proposal'] for r in json.loads((R/'reference-proposals.json').read_text()) if r['proposal']};token=(R/'benchmark-token.txt').read_text().strip();rows=[]
for index,t in enumerate(tasks):
 full=cv2.imread(t['full_remote']);fine=cv2.imread(t['remote'])
 for mode in ('four_threads_measurement','four_threads_300ms'):
  actual=mode=='four_threads_300ms';client=RemoteClient('http://192.168.137.1:18974',token,'gpu-optimized',timeout=.5 if actual else 40,max_age=.3 if actual else 40,compression='raw',joint_roi=True,station_gray=True,native_local_limit=0);client.health();times=[];answers=[];errors=[]
  for _ in range(3):
   start=time.perf_counter()
   try:
    with contextlib.redirect_stdout(io.StringIO()):reply=client.infer('joint',[full,fine],{})
    answers.append(reply['result']);errors.append(None)
   except Exception as exc:answers.append(None);errors.append(type(exc).__name__+': '+str(exc));client.close()
   times.append((time.perf_counter()-start)*1000)
  client.close();row=dict(id=t['id'],mode=mode,samples_ms=times,median_ms=statistics.median(times),results=answers,errors=errors,valid_runs=sum(a is not None and e is None for a,e in zip(answers,errors)))
  if t['id'] in manual['fine_reviewed_ids']:
   center=proposals[t['id']]['center'];row['passed_runs']=sum(bool(a is not None and e is None and np.hypot(a['u']-center[0],a['v']-center[1])<=manual['fine_tolerance_px']) for a,e in zip(answers,errors))
  rows.append(row)
 if index%8==0:print('FOUR THREADS',index+1,'/32',flush=True)
summary=[]
for mode in ('four_threads_measurement','four_threads_300ms'):
 a=[r for r in rows if r['mode']==mode];lab=[r for r in a if 'passed_runs'in r];summary.append(dict(mode=mode,cases=len(a),runs=sum(len(r['results']) for r in a),valid_runs=sum(r['valid_runs'] for r in a),timeout_runs=sum(e is not None for r in a for e in r['errors']),passed_labeled_runs=sum(r['passed_runs'] for r in lab),labeled_runs=len(lab)*3,mean_case_median_ms=statistics.mean(r['median_ms'] for r in a),p95_case_median_ms=float(np.percentile([r['median_ms'] for r in a],95))))
(R/'e2e-formal-budget.json').write_text(json.dumps(dict(summary=summary,rows=rows),indent=2));print('FORMAL BUDGET DONE',json.dumps(summary),flush=True)
