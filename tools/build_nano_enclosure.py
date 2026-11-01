"""Jetson Nano B01 紧凑外壳 Demo，所有尺寸单位为 mm。"""
import sys, json, math
from pathlib import Path
ROOT = next(p for p in Path(__file__).resolve().parents if (p/'firmware').is_dir() and (p/'tools').is_dir())
sys.path.insert(0, str(ROOT / 'tmp/nano-cad-kernel'))
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Trsf, gp_Vec
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse, BRepAlgoAPI_Common
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS, TopoDS_Shape, TopoDS_Compound
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_SOLID, TopAbs_FACE
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorGen
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.TopLoc import TopLoc_Location
from OCP.STEPCAFControl import STEPCAFControl_Writer

OUT = ROOT/'hardware/mechanical/JetsonNano紧凑外壳Demo-底座包边版-20261016'
OUT.mkdir(exist_ok=True)
(OUT/'设计记录').mkdir(exist_ok=True)
(OUT/'参考模型').mkdir(exist_ok=True)
import shutil
for filename in ['JetsonNano参考.brep','JetsonNano参考.STEP']:
    dest=OUT/'参考模型'/filename
    if not dest.exists():
        shutil.copyfile(ROOT/'hardware/mechanical/JetsonNano紧凑外壳Demo-20261016/参考模型'/filename,dest)
PARTS = OUT/'生成件'
PARTS.mkdir(exist_ok=True)

def bbox(s):
    b=Bnd_Box(); BRepBndLib.AddOptimal_s(s,b,False,False)
    a,c=b.CornerMin(),b.CornerMax()
    return [a.X(),a.Y(),a.Z(),c.X(),c.Y(),c.Z()]

def volume(s):
    p=GProp_GProps(); BRepGProp.VolumeProperties_s(s,p); return p.Mass()

def box(x,y,z,X,Y,Z):
    return BRepPrimAPI_MakeBox(gp_Pnt(x,y,z),X-x,Y-y,Z-z).Shape()

def rounded(x,y,z,X,Y,Z,r):
    s=box(x,y,z,X,Y,Z); f=BRepFilletAPI_MakeFillet(s)
    e=TopExp_Explorer(s,TopAbs_EDGE)
    while e.More():
        edge=TopoDS.Edge(e.Current()); b=bbox(edge)
        if b[5]-b[2] > Z-z-.01: f.Add(r,edge)
        e.Next()
    f.Build()
    if not f.IsDone(): raise RuntimeError('外框圆角失败')
    return f.Shape()

def cut(a,b): return BRepAlgoAPI_Cut(a,b).Shape()
def fuse(a,b): return BRepAlgoAPI_Fuse(a,b).Shape()
def cylinder(x,y,z,r,h,d=(0,0,1)):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x,y,z),gp_Dir(*d)),r,h).Shape()
def move(s,x=0,y=0,z=0):
    t=gp_Trsf();t.SetTranslation(gp_Vec(x,y,z))
    return BRepBuilderAPI_Transform(s,t,True).Shape()

print('BUILD',flush=True)
base=cut(rounded(-6.5,-21.5,-6.5,98.5,64.5,7,3),
         rounded(-4.7,-19.7,-4.5,96.7,62.7,8,1.2))
lid=cut(rounded(-6.5,-21.5,7,98.5,64.5,31.5,3),
        rounded(-4.7,-19.7,6,96.7,62.7,29.5,1.2))
# 定位唇边留 0.25 mm 单边间隙，桥接环保证与盖壁连成一个实体。
inner=box(-3.55,-18.55,4,95.55,61.55,9)
lip=cut(rounded(-4.45,-19.45,4.8,96.45,62.45,8,.95),inner)
bridge=cut(rounded(-4.95,-19.95,7,96.95,62.95,8,1.45),inner)
lid=fuse(fuse(lid,bridge),lip)
for x,y in [(0,0),(86,0),(0,58),(86,58)]:
    base=fuse(base,cylinder(x,y,-4.6,4,4.6))
    base=cut(base,cylinder(x,y,-6.6,1.4,7.2))
    # M2.5 六角螺母从底部装入，对边 5.3，深 2.3，不依赖塑料攻丝。
    poly=BRepBuilderAPI_MakePolygon()
    for i in range(6):
        angle=math.radians(30+60*i);r=5.3/math.sqrt(3)
        poly.Add(gp_Pnt(x+r*math.cos(angle),y+r*math.sin(angle),-6.6))
    poly.Close()
    pocket=BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(),gp_Vec(0,0,2.4)).Shape()
    base=cut(base,pocket)
# 后侧两颗 M2×6 螺钉：避开接缝，穿底座后锁入上盖内的普通 M2 螺母。
# 螺母槽由上方装入，槽底固定螺母中心高度；无需塑料螺纹或热熔工具。
for x in [5.5,84.5]:
    lid=fuse(lid,box(x-3.3,56.8,2.5,x+3.3,62.5,8.5))
    lid=cut(lid,cylinder(x,65,5.3,1.1,9,(0,-1,0)))
    lid=cut(lid,box(x-2.4,59.4,3.3,x+2.4,61.2,9))
    base=cut(base,cylinder(x,65,5.3,1.1,3,(0,-1,0)))
# 前沿向内延伸至 PCB 前边缘外 0.2 mm，封住接口下方的深缝。
# 下沿按 Y<-17.05 的插口前端截面测量，不能使用焊脚最低点。
base=fuse(base,box(-3.2,-21.5,-4.6,93.2,-17.2,1.8))
# 按各接口包络留净空，邻接开口少量重叠，形成阶梯轮廓。
# 既去掉接口之间的细竖片，也不按最高接口挖掉整排上方材料。
windows=[(-3.2,-23,1.0,10.5,-9.8,13.5), # DC 前端下沿 1.57
 (10,-23,1.8,29.7,-9.8,21.8), # 网口前端下沿 2.3962
 (29.2,-23,1.35,64.4,-9.8,18.7), # USB 前端下沿 1.92
 (63.3,-23,1.15,83.4,-9.8,16), # HDMI 前端下沿 1.72
 (82.9,-23,1.1,93.2,-9.8,6), # MicroUSB 前端下沿 1.6962
 (15,61.2,-2.5,48.2,66,5), # 后侧 MicroSD，避开连接器尾缘
 (-8,5.5,1.5,-3,54.5,11), # 两路 CSI 合并，取消原来仅 0.4 mm 的隔片
 (96,3,9,100,55,17)] # GPIO 线束出口
for w in windows:
    base=cut(base,box(*w));lid=cut(lid,box(*w))
# 散热器上方完全敞开，风扇可伸出壳顶；不再用条形格栅覆盖。
# 参考散热器上四孔为 (28/60,25.3/57.3)，孔距 32×32。
# 42×42 方口覆盖四孔、常见螺钉头及少量间隙，不再整片挖空散热器。
lid=cut(lid,rounded(23,20.3,28,65,62.3,34,1))
for y in [5,10,15]: base=cut(base,box(16,y,-7,73,y+2,-4))
for x in [2.5,89.5]:
    lid=fuse(lid,cylinder(x,56,28.3,6.5,3.2))
    lid=cut(lid,cylinder(x,56,27,3.25,7))

board=TopoDS_Shape()
assert BRepTools.Read_s(board,str(OUT/'参考模型/JetsonNano参考.brep'),BRep_Builder())
report={}
for name,s in [('底座',base),('上盖',lid)]:
    e=TopExp_Explorer(s,TopAbs_SOLID); n=0
    while e.More():n+=1;e.Next()
    report[name]={'valid':BRepCheck_Analyzer(s).IsValid(),'solids':n,'box_mm':bbox(s)}
    assert report[name]['valid'] and n==1, report[name]
    writer=STEPControl_Writer();writer.Transfer(s,STEPControl_AsIs)
    writer.Write(str(PARTS/(name+'.step')))
    BRepTools.Write_s(s,str(PARTS/(name+'.brep')))
    if name=='底座': printable=move(s,z=6.5)
    else:
        t=gp_Trsf()
        from OCP.gp import gp_Ax1
        t.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(1,0,0)),math.pi)
        printable=move(BRepBuilderAPI_Transform(s,t,True).Shape(),z=31.5)
    BRepMesh_IncrementalMesh(printable,.08,False,.25,True)
    stl=StlAPI_Writer()
    temporary=ROOT/'tmp'/('nano_base.stl' if name=='底座' else 'nano_lid.stl')
    assert stl.Write(printable,str(temporary)), 'STL 导出失败'
    import shutil
    shutil.copyfile(temporary,PARTS/(name+'_打印朝向.stl'))
    print(name,report[name],flush=True)

# 按包络筛选后逐实体计算干涉，避免整板布尔运算的内存峰值。
solids=[];e=TopExp_Explorer(board,TopAbs_SOLID)
while e.More():solids.append(TopoDS.Solid(e.Current()));e.Next()
for name,s in [('底座',base),('上盖',lid)]:
    collisions=[]
    for i,b in enumerate(solids):
        bounds=bbox(b)
        # 中央内部空间绝无壳体材料，直接跳过。
        if bounds[0]>0 and bounds[3]<90 and bounds[1]>4 and bounds[4]<54 and bounds[2]>.1 and bounds[5]<28:continue
        v=volume(BRepAlgoAPI_Common(s,b).Shape())
        if v>1e-4:collisions.append({'solid':i,'mm3':v,'box':bounds})
    report[name]['board_collisions']=collisions
    print('INTERFERENCE',name,len(collisions),flush=True)
report['base_lid_overlap_mm3']=volume(BRepAlgoAPI_Common(base,lid).Shape())

# 天线与 SMA 为示意件，禁止当作真实尺寸加工。
antennas=[]
for x in [2.5,89.5]:
    sma=cylinder(x,56,23,2.2,13)
    sma=fuse(sma,cylinder(x,56,31.5,4.5,2.5))
    antenna=cylinder(x,56,34,4.5,12)
    antenna=fuse(antenna,cylinder(x,56,45,3.5,70))
    antennas.extend([(f'SMA示意_{x}',sma,(.72,.55,.2)),(f'天线示意_{x}',antenna,(.06,.065,.07))])
items=[('底座',base,(.15,.24,.31)),('上盖',lid,(.23,.37,.45)),('Nano参考',board,(.32,.42,.3))]+antennas
doc=TDocStd_Document(TCollection_ExtendedString('NanoCase'))
tool=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main());colors=XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
assembly=tool.NewShape();TDataStd_Name.Set_s(assembly,TCollection_ExtendedString('Nano紧凑外壳Demo'))
for name,s,color in items:
    label=tool.AddShape(s,False);TDataStd_Name.Set_s(label,TCollection_ExtendedString(name))
    colors.SetColor(label,Quantity_Color(*color,Quantity_TOC_RGB),XCAFDoc_ColorGen)
    tool.AddComponent(assembly,label,TopLoc_Location())
tool.UpdateAssemblies();writer=STEPCAFControl_Writer();writer.Transfer(doc,STEPControl_AsIs)
writer.Write(str(PARTS/'Nano外壳装配Demo.step'))
(OUT/'设计记录/外壳校验.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print('DONE',flush=True)
