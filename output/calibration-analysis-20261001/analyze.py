"""Offline position validation; lift values deliberately excluded."""
import sys, json, csv
from pathlib import Path
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'vision'))
from height_grasp import fine_offset, _local_fine_offset, polar_inverse
from material_center_calibration import select_top_candidate
DIR=Path(__file__).resolve().parent
config=json.loads((DIR/'calibration_workflow.json').read_text(encoding='utf-8'))['height_grasp']
rows=config['fine_grasp_samples']
xy=np.array([[r['predicted_x_mm'],r['predicted_y_mm']] for r in rows])
res=np.array([[r['actual_x_mm']-r['predicted_x_mm'],r['actual_y_mm']-r['predicted_y_mm']] for r in rows])
def features(x,degree):
    a,b=(x/200).T
    return np.array([np.ones(len(x)),a,b]+([a*a,a*b,b*b] if degree==2 else [])).T
def fit(x,y,degree,ridge=0):
    f=features(x,degree); reg=np.eye(f.shape[1])*ridge;reg[0,0]=0
    return np.linalg.solve(f.T@f+reg,f.T@y)
def metrics(errors):
    e=np.linalg.norm(errors,axis=1)
    return dict(mean_mm=float(e.mean()),rms_mm=float(np.sqrt(np.mean(e**2))),p95_mm=float(np.percentile(e,95)),max_mm=float(e.max()))
report={'samples':len(rows),'baseline':metrics(res),'models':{}}
for name,degree,ridge in [('affine',1,0),('quadratic',2,0),('quadratic_ridge',2,.1),('idw',0,0)]:
    errors=[];group=[]
    for i,r in enumerate(rows):
        mask=np.arange(len(rows))!=i
        if degree: pred=features(xy[i:i+1],degree)@fit(xy[mask],res[mask],degree,ridge)
        else: pred=np.array(_local_fine_offset(dict(config,fine_grasp_samples=[s for j,s in enumerate(rows) if j!=i]),*xy[i],r['height_mm']))
        errors.append(res[i]-np.asarray(pred).reshape(2))
        # Leave out an entire image column (spatial generalization).
        mask=np.array([int(s['u']//128)!=int(r['u']//128) for s in rows])
        if degree: pred=features(xy[i:i+1],degree)@fit(xy[mask],res[mask],degree,ridge)
        else: pred=np.array(_local_fine_offset(dict(config,fine_grasp_samples=[s for j,s in enumerate(rows) if mask[j]]),*xy[i],r['height_mm']))
        group.append(res[i]-np.asarray(pred).reshape(2))
    report['models'][name]={'leave_one_out':metrics(errors),'leave_column_out':metrics(group)}
report['residual_median_mm']=np.median(res,axis=0).tolist()
for blend in (.25,.5,.75):
    results={}
    for spatial in (False,True):
        errors=[]
        for i,r in enumerate(rows):
            mask=np.array([int(s['u']//128)!=int(r['u']//128) if spatial else j!=i for j,s in enumerate(rows)])
            affine=(features(xy[i:i+1],1)@fit(xy[mask],res[mask],1)).reshape(2)
            local=np.array(_local_fine_offset(dict(config,fine_grasp_samples=[s for j,s in enumerate(rows) if mask[j]]),*xy[i],r['height_mm']))
            errors.append(res[i]-(blend*affine+(1-blend)*local))
        results['leave_column_out' if spatial else 'leave_one_out']=metrics(errors)
    report['models']['blend_'+str(blend)]=results
report['models']['production']={}
for spatial in (False,True):
    errors=[]
    for i,r in enumerate(rows):
        mask=[int(s['u']//128)!=int(r['u']//128) if spatial else j!=i for j,s in enumerate(rows)]
        pred=fine_offset(dict(config,fine_grasp_samples=[s for j,s in enumerate(rows) if mask[j]]),*xy[i],r['height_mm'])
        errors.append(res[i]-np.array(pred))
    report['models']['production']['leave_column_out' if spatial else 'leave_one_out']=metrics(errors)
camera=np.linalg.inv(config['ground_h'])@[config['camera_x_mm'],config['camera_y_mm'],1]
camera=camera[:2]/camera[2]
choices=[]
for f in (DIR/'calibration_failure_captures').glob('*.json'):
    m=json.loads(f.read_text(encoding='utf-8'));s=m.get('selected')
    if not s:continue
    near=[r for r in m.get('candidates',[]) if str(r['color'])==str(m['color']) and
          np.hypot(r['u']-s['u'],r['v']-s['v'])<100]
    if len(near)<2:continue
    seed=max(near,key=lambda r:r['quality'])
    old_near=[r for r in near if r['r']>=seed['r']*.7 and r['quality']>=seed['quality']*.65 and
              np.hypot(r['u']-seed['u'],r['v']-seed['v'])<=seed['r']*1.3]
    old=max(old_near,key=lambda r:np.hypot(r['u']-camera[0],r['v']-camera[1])+4*seed['r']*r['quality'])
    new=select_top_candidate(near,config)
    error=lambda r:float(np.hypot(r['u']-s['u'],r['v']-s['v']))
    choices.append(dict(capture=f.stem,old_error_px=error(old),new_error_px=error(new)))
report['stored_candidate_selection']=choices
with (DIR/'position-samples.csv').open('w',encoding='utf-8-sig',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(['index','u','v','actual_push_mm','actual_yaw_deg','base_error_mm',
                     'leave_one_out_error_mm','predicted_push_mm','predicted_yaw_deg'])
    for i,r in enumerate(rows):
        held=dict(config,fine_grasp_samples=[s for j,s in enumerate(rows) if j!=i])
        offset=np.array(fine_offset(held,*xy[i],r['height_mm']))
        pose=polar_inverse(*(xy[i]+offset),config)
        writer.writerow([i+1,r['u'],r['v'],r['push_mm'],r['yaw_deg'],
                         np.linalg.norm(res[i]),np.linalg.norm(res[i]-offset),
                         pose['push_mm'],pose['yaw_deg']])
(DIR/'position-validation.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))
files=list((DIR/'calibration_failure_captures').glob('*.jpg'))
tiles=[]
for f in files:
    im=cv2.imread(str(f));meta=json.loads(f.with_suffix('.json').read_text(encoding='utf-8'))
    for c in meta.get('candidates',[]): cv2.circle(im,(round(c['u']),round(c['v'])),round(c['r']),(0,255,0),1)
    p=meta.get('selected') or {}
    if 'u' in p:cv2.drawMarker(im,(round(p['u']),round(p['v'])),(0,255,255),cv2.MARKER_CROSS,16,2)
    im=cv2.resize(im,(320,240));cv2.putText(im,f.stem[9:15],(8,20),0,.5,(255,255,255),1)
    tiles.append(im)
while len(tiles)%4:tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite(str(DIR/'captures-contact.jpg'),np.vstack([np.hstack(tiles[i:i+4]) for i in range(0,len(tiles),4)]))
