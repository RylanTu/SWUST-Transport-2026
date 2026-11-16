"""真实实体安装检查，不把螺纹底孔与公称螺钉的重叠算成安装干涉。"""
import json,sys,math
from pathlib import Path
R=Path.cwd();sys.path.insert(0,str(R/'tmp/nano-cad-kernel'))
from OCP.STEPControl import STEPControl_Reader
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Trsf
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
D=R/'hardware/mechanical/麦轮紧凑联轴器Demo-20261018';plan=json.loads((D/'设计记录/assembly-plan.json').read_text(encoding='utf-8'));cache={};placed=[]
for c in plan:
 f=D/(c['part']+'.step')
 if str(f) not in cache:
  rd=STEPControl_Reader();rd.ReadFile(str(f));rd.TransferRoots();cache[str(f)]=rd.OneShape()
 t=c['tr'];tr=gp_Trsf();tr.SetValues(t[0],t[3],t[6],t[9]*1000,t[1],t[4],t[7],t[10]*1000,t[2],t[5],t[8],t[11]*1000);s=BRepBuilderAPI_Transform(cache[str(f)],tr,True).Shape();b=Bnd_Box();BRepBndLib.AddOptimal_s(s,b,False,False);placed.append(dict(c,shape=s,bounds=list(b.CornerMin().Coord())+list(b.CornerMax().Coord())))
checks=[]
for c in (c for c in placed if c['name'].startswith('适配器')):
 for other in placed:
  if not any(v in other['name'] for v in ('电机','麦克纳姆轮')) or other['name'].startswith(('适配器','M3_')):continue
  a,b=c['bounds'],other['bounds']
  if any(a[i+3]<b[i] or b[i+3]<a[i] for i in range(3)):continue
  common=BRepAlgoAPI_Common(c['shape'],other['shape']).Shape();p=GProp_GProps();BRepGProp.VolumeProperties_s(common,p);checks.append(dict(adapter=c['name'],other=other['name'],overlap_mm3=p.Mass()))
minimum=min(c['bounds'][2] for c in placed);maximum=max(c['bounds'][5] for c in placed);floor=next(c for c in placed if c['name']=='底板');rows=[{k:v for k,v in c.items() if k!='shape'} for c in placed]
print(json.dumps(dict(checks=checks,total_z_bounds=[minimum,maximum],floor_z_bounds=[floor['bounds'][2],floor['bounds'][5]]),ensure_ascii=True,indent=2));(D/'设计记录/实体装配检查.json').write_text(json.dumps(dict(checks=checks,components=rows,total_z_bounds=[minimum,maximum],floor_z_bounds=[floor['bounds'][2],floor['bounds'][5]]),ensure_ascii=False,indent=2),encoding='utf-8')
assert max((r['overlap_mm3'] for r in checks),default=0)<.001
assert minimum>=floor['bounds'][2]-.001 and maximum<=floor['bounds'][5]+.001
