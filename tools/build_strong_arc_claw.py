"""保厚圆弧夹爪：120°开口弧、7 mm夹持带、锥面让位，单位mm。"""
import sys,math,json,shutil
from pathlib import Path
ROOT=next(p for p in Path(__file__).resolve().parents if (p/'firmware').is_dir())
sys.path.insert(0,str(ROOT/'tmp/nano-cad-kernel'))
from OCP.gp import gp_Pnt,gp_Dir,gp_Ax2,gp_Ax1,gp_Trsf,gp_Vec
from OCP.TopoDS import TopoDS_Shape,TopoDS
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder,BRepPrimAPI_MakeCone,BRepPrimAPI_MakeBox
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut,BRepAlgoAPI_Fuse,BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.STEPControl import STEPControl_Writer,STEPControl_AsIs
from OCP.IGESControl import IGESControl_Writer
OUT=ROOT/'hardware/mechanical/保厚圆弧夹爪Demo-20261016';OUT.mkdir(exist_ok=True)
old=TopoDS_Shape();assert BRepTools.Read_s(old,str(ROOT/'hardware/mechanical/环形夹爪视野优化Demo-20261016/原夹爪参考.brep'),BRep_Builder())
ANGLE=math.radians(120);PHI=math.radians(-15);WALL=6.3
def cone(r1,r2,z,h,angle=2*math.pi):
 ax=gp_Ax2(gp_Pnt(0,2,z),gp_Dir(0,0,1),gp_Dir(math.cos(PHI),math.sin(PHI),0))
 if abs(r1-r2)<1e-9:return BRepPrimAPI_MakeCylinder(ax,r1,h,angle).Shape()
 return BRepPrimAPI_MakeCone(ax,r1,r2,h,angle).Shape()
def cut(a,b):return BRepAlgoAPI_Cut(a,b).Shape()
def fuse(a,b):
 op=BRepAlgoAPI_Fuse(a,b);op.SimplifyResult(True,True);return op.Shape()
def vol(s):
 p=GProp_GProps();BRepGProp.VolumeProperties_s(s,p);return p.Mass()
def save(s,name):
 BRepTools.Write_s(s,str(OUT/(name+'.brep')))
 w=STEPControl_Writer();w.Transfer(s,STEPControl_AsIs);w.Write(str(OUT/(name+'.step')))
def solid_count(s):
 e=TopExp_Explorer(s,TopAbs_SOLID);n=0
 while e.More():n+=1;e.Next()
 return n
# 只重建环部，安装端与两支撑臂沿用原模型。
stem=cut(old,cone(21.2,21.2,-30.2,16.3))
profile=[(-30.1,15.6),(-28.1,15.6),(-27.6,15.1),(-20.6,15.1),(-20.1,15.5),(-14,15.5+6.1*10/44)]
ring=None
for (z1,r1),(z2,r2) in zip(profile,profile[1:]):
 segment=cut(cone(r1+WALL,r2+WALL,z1,z2-z1,ANGLE),cone(r1,r2,z1,z2-z1))
 ring=segment if ring is None else fuse(ring,segment)
claw=fuse(stem,ring)
assert BRepCheck_Analyzer(claw).IsValid() and solid_count(claw)==1
mount=BRepPrimAPI_MakeBox(gp_Pnt(-50,-50,-66),100,100,35.7).Shape()
changed_mount=vol(cut(BRepAlgoAPI_Common(old,mount).Shape(),BRepAlgoAPI_Common(claw,mount).Shape()))+vol(cut(BRepAlgoAPI_Common(claw,mount).Shape(),BRepAlgoAPI_Common(old,mount).Shape()))
assert changed_mount<1e-5
# 物块包络：顶部Ø30×8，下接高44的锥面、底部Ø50×8。
block=fuse(cone(15,15,-28.1,8),cone(15,25,-20.1,44))
block=fuse(block,cone(25,25,23.9,8))
intersection=vol(BRepAlgoAPI_Common(claw,block).Shape())
assert intersection<1e-4,intersection
turn=gp_Trsf();turn.SetRotation(gp_Ax1(gp_Pnt(0,2,0),gp_Dir(0,0,1)),math.pi)
other=BRepBuilderAPI_Transform(claw,turn,True).Shape()
pair_interference=vol(BRepAlgoAPI_Common(claw,other).Shape())
# 此配合样例仅为同心相对布置，不代替实际齿轮闭合运动。
save(claw,'保厚圆弧夹爪');save(block,'物块尺寸包络');save(other,'另一侧夹爪_同心配合示意')
w=IGESControl_Writer('MM',1);w.AddShape(claw);w.ComputeModel();assert w.Write(str(ROOT/'tmp/claw_strong_arc.igs'))
t=gp_Trsf();t.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,0,0)),math.pi)
printed=BRepBuilderAPI_Transform(claw,t,True).Shape();t=gp_Trsf();t.SetTranslation(gp_Vec(0,0,-14));printed=BRepBuilderAPI_Transform(printed,t,True).Shape()
BRepMesh_IncrementalMesh(printed,.05,False,.2,True);stl=StlAPI_Writer();assert stl.Write(printed,str(ROOT/'tmp/claw_strong_arc.stl'))
shutil.copyfile(ROOT/'tmp/claw_strong_arc.stl',OUT/'保厚圆弧夹爪_打印朝向.stl')
report={'valid':True,'solids':1,'arc_degrees':120,'contact_radius_mm':15.1,'contact_height_mm':7,
 'contact_z_range_mm':[-27.6,-20.6],'radial_wall_mm':6.3,'profile_z_inner_radius_mm':profile,
 'max_outer_radius_mm':max(r+WALL for z,r in profile),'source_outer_radius_mm':21,
 'mount_region_change_mm3':changed_mount,'block_envelope_interference_mm3':intersection,
 'opposite_demo_claw_interference_mm3':pair_interference,'original_volume_mm3':vol(old),'new_volume_mm3':vol(claw),
 'pair_pose_note':'同心相对示意，未验证实车铰链运动、夹紧角或强度'}
(OUT/'几何检查.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
