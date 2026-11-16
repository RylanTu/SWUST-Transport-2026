"""基于实际轮毂与整车安装坐标的紧凑法兰联轴器，单位mm。"""
import sys,json,math,shutil,hashlib
from pathlib import Path
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'tmp/nano-cad-kernel'))
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder,BRepPrimAPI_MakeCone
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse,BRepAlgoAPI_Cut,BRepAlgoAPI_Common
from OCP.gp import gp_Ax2,gp_Pnt,gp_Dir,gp_Trsf
from OCP.STEPControl import STEPControl_Reader,STEPControl_Writer,STEPControl_AsIs
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepTools import BRepTools
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.TopAbs import TopAbs_EDGE
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GeomAbs import GeomAbs_Circle
from OCP.TopoDS import TopoDS
OUT=R/'hardware/mechanical/麦轮紧凑联轴器Demo-20261018'
for d in ('生成件','参考件','设计记录'): (OUT/d).mkdir(parents=True,exist_ok=True)
A=R/'output/wheel-coupler-20261018';params=dict(shaft_nominal=5,shaft_length_user=20.5,d_section_user=18,body_length=21.5,flange_d=57,flange_t=1.8,hub_d=20,pilot_length=2,pcd=47.5,boss_length=6,back_gap=.5,screw_head_d=6,screw_head_h=1.3,screw_length=50)

def cyl(radius,height,z=0,x=0,y=0,direction=(0,0,1)):
 return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x,y,z),gp_Dir(*direction)),radius,height).Shape()
def fuse(a,b):return BRepAlgoAPI_Fuse(a,b).Shape()
def cut(a,b):return BRepAlgoAPI_Cut(a,b).Shape()
def load(p):
 r=STEPControl_Reader();assert r.ReadFile(str(p));assert r.TransferRoots()>0;return r.OneShape()
def save(shape,name,folder='生成件',stl=False):
 assert BRepCheck_Analyzer(shape).IsValid(),name
 w=STEPControl_Writer();w.Transfer(shape,STEPControl_AsIs);w.Write(str(OUT/folder/(name+'.step')))
 BRepTools.Write_s(shape,str(OUT/folder/(name+'.brep')))
 if stl:
  BRepMesh_IncrementalMesh(shape,.03,False,.12,True);writer=StlAPI_Writer();writer.ASCIIMode=False;temporary=R/'tmp/wheel-coupler-export.stl';writer.Write(shape,str(temporary));assert temporary.stat().st_size>84;shutil.copyfile(temporary,OUT/folder/(name+'.stl'))
 return folder+'/'+name
results={}
for printed in (True,False):
 name='联轴器_打印验证_PLA-PETG' if printed else '联轴器_CNC铝合金_试制'
 shaft=5.25 if printed else 5.02;pilot=21.65 if printed else 21.9;boss=4.7 if printed else 4.85;t=params['flange_t'];length=params['body_length']
 s=fuse(cyl(params['flange_d']/2,t),cyl(params['hub_d']/2,length-.4));s=fuse(s,BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0,0,length-.4),gp_Dir(0,0,1)),10,9.6,.4).Shape());s=fuse(s,cyl(pilot/2,params['pilot_length'],t))
 points=[]
 for i in range(6):
  angle=i*math.pi/3;x=params['pcd']/2*math.cos(angle);y=params['pcd']/2*math.sin(angle);points.append((x,y))
  s=fuse(s,cyl(boss/2,t+params['boss_length'],0,x,y))
  # 根部避空槽使刀具圆角留在轮毂接触面以下，不胀大进入5mm孔的柱根。
  ring=cut(cyl(3.3,.65,t-.6,x,y),cyl(boss/2,.85,t-.7,x,y));s=cut(s,ring)
 fillet=BRepFilletAPI_MakeFillet(s);edges=TopExp_Explorer(s,TopAbs_EDGE);n=0
 while edges.More():
  e=TopoDS.Edge(edges.Current());c=BRepAdaptor_Curve(e)
  if c.GetType()==GeomAbs_Circle:
   circle=c.Circle()
   if abs(circle.Radius()-boss/2)<1e-5 and abs(circle.Location().Z()-(t-.6))<1e-5:fillet.Add(.25,e);n+=1
  edges.Next()
 fillet.Build()
 if n and fillet.IsDone():s=fillet.Shape()
 for x,y in points:s=cut(s,cyl(1.25,t+params['boss_length']+2,-1,x,y))
 s=cut(s,cyl(shaft/2,length+2,-1));s=cut(s,BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0,0,0),gp_Dir(0,0,1)),shaft/2+.3,shaft/2,.3).Shape())
 for z,direction in ((9.5,(1,0,0)),(15.5,(0,1,0))):s=cut(s,cyl(1.65,12,z,direction=direction))
 sol=TopExp_Explorer(s,TopAbs_SOLID);count=0
 while sol.More():count+=1;sol.Next()
 assert count==1,(name,count)
 prop=GProp_GProps();BRepGProp.VolumeProperties_s(s,prop)
 base=save(s,name,stl=True);results[base]=dict(bore=shaft,pilot=pilot,boss=boss,volume_mm3=prop.Mass(),solid_count=count,valid=True,threads='6x M3 + 2x M4: modeled tap drills only, no helical threads')
# 螺钉外形依据NBK SSHS-M3-50-FT，螺纹按公称包络占位。
bolt=fuse(cyl(1.5,50,-50),cyl(3,1.3));save(bolt,'M3x50_极低头1.3_占位')
for src,name in [('reference-15.step','底板_原装位置参考'),('reference-11.step','电机支架_原件参考'),('reference-2.step','42电机本体_原件参考')]:save(load(A/src),name,'参考件')
wheel_dir=Path('C:/Users/Rylan/Downloads/【批量下载】100mm麦轮_左等/_pcs_.appdata/ent/sharedir/101211629/1.机械相关图纸/车轮相关/麦轮/100mm麦轮')
for hand in ('左','右'):save(load(wheel_dir/('100mm麦轮_'+hand+'.stp')),'麦轮_'+hand,'参考件')
# SolidWorks矩阵按每个局部基向量在装配中的坐标排列，平移单位m。
rows=[]
for line in (A/'assembly-audit.tsv').read_text(encoding='utf-8-sig').splitlines():
 a=line.split('\t')
 if a[0]=='component':rows.append(dict(name=a[1],path=a[2],box=list(map(float,a[4].split(','))) if a[4] else[],tr=list(map(float,a[5].split(','))) if a[5] else[]))
top=[r for r in rows if '/' not in r['name']];floor=next(r for r in top if '底板3A' in r['name']);floor_center=(floor['box'][2]+floor['box'][5])/2
components=[dict(name='底板',part='参考件/底板_原装位置参考',tr=floor['tr'])];audit=[]
for r in top:
 if '42步进电机支架' in r['name']:components.append(dict(name=r['name'],part='参考件/电机支架_原件参考',tr=r['tr']))
for r in rows:
 if r['name'].split('/')[0].endswith(('-5','-6','-7','-8')) and r['name'].endswith('/42_STEPPER_MOTOR.STEP-1'):components.append(dict(name='电机_'+str(len(components)),part='参考件/42电机本体_原件参考',tr=r['tr']))
for r in top:
 if '100mm麦克纳姆轮' not in r['name']:continue
 tr=r['tr'];side=1 if tr[11]>floor_center else -1
 # 支架最外端相对底板中心81mm；留0.5mm旋转间隙，法兰1.8mm。
 origin=[tr[9],tr[10],floor_center+side*(81+params['back_gap'])/1000]
 ax=tr[:3];ay=tr[6:9];az=[-v for v in tr[3:6]]
 ctr=ax+ay+az+origin+[1,0,0,0]
 # 轮子中央止口凸出端面0.018mm，定位面按47.92929mm放置；不修改轮子实体。
 wt=tr[:];wt[11]=origin[2]+side*(params['flange_t']+47.92928999992)/1000
 name=r['name'];hand='右' if '右' in name else '左';components.append(dict(name=name,part='参考件/麦轮_'+hand,tr=wt));components.append(dict(name='适配器_'+name,part='生成件/联轴器_CNC铝合金_试制',tr=ctr))
 for j,(x,y) in enumerate(points):
  v=[x,y,params['flange_t']+50];bt=ctr[:];bt[9:12]=[origin[k]+(ax[k]*v[0]+ay[k]*v[1]+az[k]*v[2])/1000 for k in range(3)];components.append(dict(name='M3_'+name+'_'+str(j+1),part='生成件/M3x50_极低头1.3_占位',tr=bt))
 wheel_outer=abs((origin[2]-floor_center)*1000)+params['flange_t']+50
 hardware_outer=wheel_outer+params['screw_head_h']
 audit.append(dict(wheel=name,side=side,wheel_half_span_mm=wheel_outer,hardware_half_span_mm=hardware_outer,board_half_width_mm=135,wheel_margin_mm=135-wheel_outer,hardware_margin_mm=135-hardware_outer))
assert len(audit)==4 and min(a['hardware_margin_mm'] for a in audit)>0
(OUT/'设计记录/参数与接口.json').write_text(json.dumps(dict(parameters=params,variants=results,board_width_mm=270,hardware_total_width_mm=2*audit[0]['hardware_half_span_mm'],wheels=audit,source='Original source files untouched; round bore accepts 5mm D shaft; actual shaft tolerance pending.',fastener_source='https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/lowsmallheadscrew/SSHS-FT/SSHS-M3-FT/'),ensure_ascii=False,indent=2),encoding='utf-8')
(OUT/'设计记录/assembly-plan.json').write_text(json.dumps(components,ensure_ascii=False,indent=2),encoding='utf-8');print('BUILT',len(components),'components; width',2*audit[0]['hardware_half_span_mm'])
