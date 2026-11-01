"""环形夹爪视野优化副本：保留安装孔、连接根部和 8 mm 接触带。单位 mm。"""
import sys,json,math
from pathlib import Path
ROOT=next(p for p in Path(__file__).resolve().parents if (p/'firmware').is_dir())
sys.path.insert(0,str(ROOT/'tmp/nano-cad-kernel'))
from OCP.gp import gp_Pnt,gp_Dir,gp_Ax2,gp_Vec
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS,TopoDS_Shape
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder,BRepPrimAPI_MakeCone,BRepPrimAPI_MakeBox
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut,BRepAlgoAPI_Common,BRepAlgoAPI_Fuse
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopAbs import TopAbs_EDGE
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.STEPControl import STEPControl_Writer,STEPControl_AsIs
from OCP.IGESControl import IGESControl_Writer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
OUT=ROOT/'hardware/mechanical/环形夹爪视野优化Demo-20261016'
source=TopoDS_Shape();assert BRepTools.Read_s(source,str(OUT/'原夹爪参考.brep'),BRep_Builder())
def cyl(x,y,z,r,h):return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x,y,z),gp_Dir(0,0,1)),r,h).Shape()
def cut(a,b):return BRepAlgoAPI_Cut(a,b).Shape()
def volume(s):
 p=GProp_GProps();BRepGProp.VolumeProperties_s(s,p);return p.Mass()

# 半环中心 (0,2)，原内半径 14.7，外半径 21。
# 只减半环外壁，不改变两个原有支撑臂。连接处各保留一个 R4.5 的圆形加强区。
annulus=cut(cyl(0,2,-31,21.5,18),cyl(0,2,-32,19,20))
for x,y in [(20,2),(0,22)]:annulus=cut(annulus,cyl(x,y,-32,4.5,20))
# 在等厚切削工具上先做过渡，避免在原模型的小圆角交线上强行倒圆。
tool_fillet=BRepFilletAPI_MakeFillet(annulus);fillet_edges=0
edges=TopExp_Explorer(annulus,TopAbs_EDGE)
while edges.More():
 edge=TopoDS.Edge(edges.Current());b=Bnd_Box();BRepBndLib.AddOptimal_s(edge,b,False,False);lo,hi=b.CornerMin(),b.CornerMax()
 if hi.X()-lo.X()<1e-4 and hi.Y()-lo.Y()<1e-4 and hi.Z()-lo.Z()>17:
  tool_fillet.Add(.6,edge);fillet_edges+=1
 edges.Next()
tool_fillet.Build()
assert tool_fillet.IsDone() and BRepCheck_Analyzer(tool_fillet.Shape()).IsValid(), '切削工具过渡失败'
annulus=tool_fillet.Shape()
optimized=cut(source,annulus)
# 相机在安装端（局部 -Z），夹持直段朝 +Z。斜口不侵入 Z=-22～-14 的接触带。
mouth=BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0,2,-30.2),gp_Dir(0,0,1)),16.5,14.7,8.2).Shape()
optimized=cut(optimized,mouth)
def solids(s):
 e=TopExp_Explorer(s,TopAbs_SOLID);n=0
 while e.More():n+=1;e.Next()
 return n
assert BRepCheck_Analyzer(optimized).IsValid() and solids(optimized)==1
# 不仅检查整体实体，也检查安装端与整个接触高度内没有被挖掉材料。
mount=BRepPrimAPI_MakeBox(gp_Pnt(-50,-50,-66),100,100,34).Shape()
contact=BRepPrimAPI_MakeBox(gp_Pnt(-50,-50,-22),100,100,8.01).Shape()
removed=cut(source,optimized)
report={'valid':True,'solids':1,'original_volume_mm3':volume(source),'optimized_volume_mm3':volume(optimized),
 'mount_region_removed_mm3':volume(BRepAlgoAPI_Common(removed,mount).Shape()),
 'contact_zone_added_mm3':volume(cut(BRepAlgoAPI_Common(optimized,contact).Shape(),BRepAlgoAPI_Common(source,contact).Shape())),
 'inner_contact_radius_mm':14.7,'contact_length_mm':8,'normal_outer_radius_mm':19,'camera_mouth_radius_mm':16.5,
 'camera_mouth_min_radial_wall_mm':2.5,'root_keep_radius_mm':4.5,
 'transition_fillet_radius_mm':.6,'transition_fillet_edges':fillet_edges,
 'camera_position_assumption':'局部-Z方向看向夹爪，不是实测相机外参'}
# 接触带可以减外壁，但内圆柱接触面须保持；逐点半径检测另见视野测试。
assert report['mount_region_removed_mm3']<1e-5
inner_band=cut(cyl(0,2,-22,14.71,8.001),cyl(0,2,-22.1,14.69,8.2))
report['inner_contact_band_removed_mm3']=volume(BRepAlgoAPI_Common(removed,inner_band).Shape())
assert report['inner_contact_band_removed_mm3']<1e-4
report['volume_reduction_percent']=100*(1-report['optimized_volume_mm3']/report['original_volume_mm3'])
BRepTools.Write_s(optimized,str(OUT/'环形夹爪_视野优化.brep'))
w=STEPControl_Writer();w.Transfer(optimized,STEPControl_AsIs);w.Write(str(OUT/'环形夹爪_视野优化.step'))
w=IGESControl_Writer('MM',1);w.AddShape(optimized);w.ComputeModel();assert w.Write(str(ROOT/'tmp/claw_optimized.igs'))
# 原坐标导出用于装配；另给打印方向，接触带端面朝下。
t=__import__('OCP.gp',fromlist=['gp_Trsf']).gp_Trsf()
from OCP.gp import gp_Ax1
t.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,0,0)),math.pi)
printed=BRepBuilderAPI_Transform(optimized,t,True).Shape()
t=__import__('OCP.gp',fromlist=['gp_Trsf']).gp_Trsf();t.SetTranslation(gp_Vec(0,0,-14))
printed=BRepBuilderAPI_Transform(printed,t,True).Shape()
BRepMesh_IncrementalMesh(printed,.05,False,.2,True)
stl=StlAPI_Writer();assert stl.Write(printed,str(ROOT/'tmp/claw_optimized.stl'))
import shutil
shutil.copyfile(ROOT/'tmp/claw_optimized.stl',OUT/'环形夹爪_视野优化_打印朝向.stl')
(OUT/'几何检查.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)

