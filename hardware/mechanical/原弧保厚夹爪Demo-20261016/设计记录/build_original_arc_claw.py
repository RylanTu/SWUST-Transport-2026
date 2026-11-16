"""原夹持弧保留：不改内径/角度/端部，只让下部外扩避让锥面。"""
import sys,math,json,shutil
sys.stdout.reconfigure(encoding='utf8')
from pathlib import Path
ROOT=next(p for p in Path(__file__).resolve().parents if (p/'firmware').is_dir())
sys.path.insert(0,str(ROOT/'tmp/nano-cad-kernel'))
from OCP.gp import gp_Pnt,gp_Dir,gp_Ax2,gp_Ax1,gp_Trsf,gp_Vec,gp_Pln
from OCP.TopoDS import TopoDS,TopoDS_Shape
from OCP.BRep import BRep_Builder,BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.BRepTools import BRepTools
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace,BRepBuilderAPI_Transform
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox,BRepPrimAPI_MakeCylinder,BRepPrimAPI_MakeCone
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common,BRepAlgoAPI_Cut,BRepAlgoAPI_Fuse
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE,TopAbs_SOLID
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.STEPControl import STEPControl_Writer,STEPControl_AsIs
from OCP.IGESControl import IGESControl_Writer
OUT=ROOT/'hardware/mechanical/原弧保厚夹爪Demo-20261016';OUT.mkdir(exist_ok=True)
old=TopoDS_Shape();assert BRepTools.Read_s(old,str(ROOT/'hardware/mechanical/环形夹爪视野优化Demo-20261016/原夹爪参考.brep'),BRep_Builder())
def common(a,b):return BRepAlgoAPI_Common(a,b).Shape()
def cut(a,b):return BRepAlgoAPI_Cut(a,b).Shape()
def fuse(a,b):
 op=BRepAlgoAPI_Fuse(a,b);op.SimplifyResult(True,True);return op.Shape()
def box(z1,z2):return BRepPrimAPI_MakeBox(gp_Pnt(-60,-60,z1),120,120,z2-z1).Shape()
def vol(s):
 p=GProp_GProps();BRepGProp.VolumeProperties_s(s,p);return p.Mass()
def count(s,kind):
 e=TopExp_Explorer(s,kind);n=0
 while e.More():n+=1;e.Next()
 return n
# 保留原半环的精确截面，不能用另画圆弧或角度近似替换。
face=BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0,0,-18),gp_Dir(0,0,1)),-60,60,-60,60).Face()
section=common(old,face);assert count(section,TopAbs_FACE)==1
e=TopExp_Explorer(section,TopAbs_FACE);wire=BRepTools.OuterWire_s(TopoDS.Face(e.Current()))
# 上方包括安装孔、支撑臂、根部和原夹持内圆，全部保持原样。
CONTACT_END=-21.1
kept=common(old,box(-66,CONTACT_END))
profile=[(CONTACT_END,1.0),(-20.6,15.5/14.7),(-14,17/14.7)]
loft=BRepOffsetAPI_ThruSections(True,True,1e-7)
for z,scale in profile:
 t=gp_Trsf();t.SetScale(gp_Pnt(0,2,-18),scale)
 w=BRepBuilderAPI_Transform(wire,t,True).Shape()
 t=gp_Trsf();t.SetTranslation(gp_Vec(0,0,z+18));w=BRepBuilderAPI_Transform(w,t,True).Shape()
 loft.AddWire(TopoDS.Wire(w))
loft.Build();assert loft.IsDone()
claw=fuse(kept,loft.Shape())
assert BRepCheck_Analyzer(claw).IsValid() and count(claw,TopAbs_SOLID)==1
# 验证原夹持弧、根部和安装端的保留区域没有增料或减料。
preserved=box(-66,CONTACT_END-.001)
change=vol(cut(common(old,preserved),common(claw,preserved)))+vol(cut(common(claw,preserved),common(old,preserved)))
assert change<1e-4,change
def cone(r1,r2,z,h):
 ax=gp_Ax2(gp_Pnt(0,2,z),gp_Dir(0,0,1))
 return BRepPrimAPI_MakeCylinder(ax,r1,h).Shape() if abs(r1-r2)<1e-9 else BRepPrimAPI_MakeCone(ax,r1,r2,h).Shape()
# 模型配合高度：物块顶面 -28.6，颈部底 -20.6；只验证名义包络。
neck=cone(15,15,-28.6,8);taper=cone(15,25,-20.6,44);bottom=cone(25,25,23.4,8)
block=fuse(fuse(neck,taper),bottom)
taper_interference=vol(common(claw,taper));assert taper_interference<1e-4,taper_interference
neck_overlap=vol(common(claw,neck))
t=gp_Trsf();t.SetRotation(gp_Ax1(gp_Pnt(0,2,0),gp_Dir(0,0,1)),math.pi)
other=BRepBuilderAPI_Transform(claw,t,True).Shape()
for name,s in [('原弧保厚夹爪',claw),('另一侧夹爪_同心示意',other),('物块尺寸包络',block)]:
 BRepTools.Write_s(s,str(OUT/(name+'.brep')))
 w=STEPControl_Writer();w.Transfer(s,STEPControl_AsIs);w.Write(str(OUT/(name+'.step')))
for name,s in [('original_arc_claw',claw),('original_arc_block',block)]:
 w=IGESControl_Writer('MM',1);w.AddShape(s);w.ComputeModel();assert w.Write(str(ROOT/'tmp'/(name+'.igs')))
t=gp_Trsf();t.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,0,0)),math.pi)
printed=BRepBuilderAPI_Transform(claw,t,True).Shape();t=gp_Trsf();t.SetTranslation(gp_Vec(0,0,-14));printed=BRepBuilderAPI_Transform(printed,t,True).Shape()
BRepMesh_IncrementalMesh(printed,.05,False,.2,False)
faces=TopExp_Explorer(printed,TopAbs_FACE);missing_mesh=0
while faces.More():
 if BRep_Tool.Triangulation_s(TopoDS.Face(faces.Current()),TopLoc_Location()) is None:missing_mesh+=1
 faces.Next()
assert missing_mesh==0, ('未生成网格的面',missing_mesh)
w=StlAPI_Writer();assert w.Write(printed,str(ROOT/'tmp/original_arc_claw.stl'))
shutil.copyfile(ROOT/'tmp/original_arc_claw.stl',OUT/'原弧保厚夹爪_打印朝向.stl')
report={'valid':True,'solids':1,'original_contact_radius_mm':14.7,'contact_radius_changed':False,'contact_arc_and_end_profile_changed':False,
 'preserved_region_change_mm3':change,'contact_height_approx_mm':7.000505,'contact_end_z_mm':CONTACT_END,
 'original_wall_mm':6.3,'lower_wall_min_mm':6.3,'lower_wall_max_mm':6.3*17/14.7,
 'lower_max_outer_radius_mm':21*17/14.7,'lower_profile_z_scale':profile,
 'taper_interference_mm3':taper_interference,'neck_nominal_concentric_interference_mm3':neck_overlap,
 'neck_interference_note':'原Ø29.4与物块Ø30同心时有原有过盈，保留用户要求的原夹持弧；未作为实际夹紧姿态',
 'original_volume_mm3':vol(old),'new_volume_mm3':vol(claw),'strength_validated':False}
(OUT/'几何检查.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
