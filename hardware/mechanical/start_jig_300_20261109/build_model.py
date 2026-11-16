"""300mm内净空间的分体L形发车定位器。单位mm，模型/网格由同一实体生成。
运行需OpenCascade OCP；不调用SolidWorks，不修改任何现有整车模型。
"""
import sys, json, math, struct
from pathlib import Path
OUT = Path(__file__).resolve().parent
ROOT = next(p for p in OUT.parents if (p/'firmware').is_dir())
sys.path.insert(0,str(ROOT/'tmp/nano-cad-kernel'))
import numpy as np
from OCP.gp import gp_Pnt,gp_Dir,gp_Ax1,gp_Ax2,gp_Vec,gp_Trsf
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox,BRepPrimAPI_MakeCylinder,BRepPrimAPI_MakePrism
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon,BRepBuilderAPI_MakeFace,BRepBuilderAPI_Transform
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse,BRepAlgoAPI_Cut,BRepAlgoAPI_Common
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.STEPControl import STEPControl_Writer,STEPControl_AsIs
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID

PARAMETERS = dict(clear_length=300.,wall_height=120.,wall_thickness=6.,
                  foot_width=38.,foot_thickness=8.,hole_diameter=3.2,
                  nut_across_flats=6.,nut_depth=2.8,splice_thickness=4.,
                  locating_clearance_per_side=.2,print_volume=[250,250,250])

def box(x,y,z,dx,dy,dz):
    return BRepPrimAPI_MakeBox(gp_Pnt(x,y,z),dx,dy,dz).Shape()

def cylinder(x,y,z,r,h):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x,y,z),gp_Dir(0,0,1)),r,h).Shape()

def boolean(op,a,b):
    job=op(a,b);job.Build()
    if not job.IsDone():raise RuntimeError('Boolean failed')
    return job.Shape()

def fuse(a,b):return boolean(BRepAlgoAPI_Fuse,a,b)
def cut(a,b):return boolean(BRepAlgoAPI_Cut,a,b)
def common(a,b):return boolean(BRepAlgoAPI_Common,a,b)

def prism(points,vector):
    wire=BRepBuilderAPI_MakePolygon()
    for p in points:wire.Add(gp_Pnt(*p))
    wire.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(),gp_Vec(*vector)).Shape()

def move(s,x=0,y=0,z=0):
    t=gp_Trsf();t.SetTranslation(gp_Vec(x,y,z))
    return BRepBuilderAPI_Transform(s,t,True).Shape()

def rotate(s,axis,angle):
    t=gp_Trsf();t.SetRotation(gp_Ax1(gp_Pnt(0,0,0),gp_Dir(*axis)),math.radians(angle))
    return BRepBuilderAPI_Transform(s,t,True).Shape()

def bounds(s):
    b=Bnd_Box();BRepBndLib.AddOptimal_s(s,b,False,False)
    lo,hi=b.CornerMin(),b.CornerMax()
    return np.array([lo.X(),lo.Y(),lo.Z(),hi.X(),hi.Y(),hi.Z()])

def volume(s):
    g=GProp_GProps();BRepGProp.VolumeProperties_s(s,g);return g.Mass()

def nut(x,y):
    r=PARAMETERS['nut_across_flats']/math.sqrt(3)
    return prism([(x+r*math.cos(i*math.pi/3),y+r*math.sin(i*math.pi/3),-.1)
                  for i in range(6)],(0,0,PARAMETERS['nut_depth']+.1))

def bridge():
    # 外侧压板48×24×4；底部两个6×4×1.8凸台，安装到8mm厚底脚顶面。
    s=box(-24,-12,8,48,24,4)
    for x in (-12,12):
        s=fuse(s,box(x-3,-2,6.2,6,4,2.0))
        for y in (-6,6):s=cut(s,cylinder(x,y,5,1.6,9))
    return s

def wall_x(first):
    start,end=(-38,150) if first else (150,300)
    s=box(start,-38,0,end-start,38,8)
    ws=-6 if first else start
    s=fuse(s,box(ws,-6,0,end-ws,6,120))
    for x in ((40,100) if first else (200,270)):
        s=fuse(s,prism([(x-2.5,-6,8),(x-2.5,-32,8),(x-2.5,-6,105)],(5,0,0)))
    return s

def wall_y(first):
    # 交换坐标并平移，让Y挡板从y=0开始，与X挡板在内角准确相接。
    start,end=(0,150) if first else (150,300)
    s=box(-38,start,0,38,end-start,8)
    s=fuse(s,box(-6,start,0,6,end-start,120))
    for y in ((40,100) if first else (200,270)):
        s=fuse(s,prism([(-6,y-2.5,8),(-32,y-2.5,8),(-6,y-2.5,105)],(0,5,0)))
    return s

def export_step(s,path):
    w=STEPControl_Writer();w.Transfer(s,STEPControl_AsIs)
    if int(w.Write(str(path)))!=1:raise RuntimeError('STEP write failed')

def mesh_check(path):
    data=path.read_bytes();n=struct.unpack_from('<I',data,80)[0]
    assert len(data)==84+50*n
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
    tri=np.frombuffer(data,dtype,offset=84)['vertices'].astype(float)
    vertices,ids=np.unique(np.round(tri.reshape(-1,3),5),axis=0,return_inverse=True)
    faces=ids.reshape(-1,3)
    edge=np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]])
    _,counts=np.unique(np.sort(edge,axis=1),axis=0,return_counts=True)
    assert np.all(counts==2),'Non-manifold STL'
    signed=np.einsum('ij,ij->i',tri[:,0],np.cross(tri[:,1],tri[:,2])).sum()/6
    area=np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)
    assert signed>0 and area.min()>1e-9
    return dict(triangles=n,watertight=True,volume_mm3=float(signed),
                bounds_mm=[vertices.min(axis=0).tolist(),vertices.max(axis=0).tolist()])

def build():
    for d in ('STL','STEP','preview'):(OUT/d).mkdir(exist_ok=True)
    parts={'A_X_corner':wall_x(True),'B_X_end':wall_x(False),
           'C_Y_corner':wall_y(True),'D_Y_end':wall_y(False)}
    # 所有螺钉垂直穿过外侧底脚，内侧120mm接触面没有孔口/螺钉头。
    connections=[(150,-22,False),(-22,150,True),(-22,0,True)]
    holes=[]
    for cx,cy,turned in connections:
        for u in (-12,12):
            x,y=(cx,cy+u) if turned else (cx+u,cy)
            for key in parts:
                parts[key]=cut(parts[key],box(x-(2.2 if turned else 3.2),
                    y-(3.2 if turned else 2.2),6,
                    4.4 if turned else 6.4,6.4 if turned else 4.4,2.1))
            for v in (-6,6):
                hx,hy=(cx-v,cy+u) if turned else (cx+u,cy+v)
                holes.append((hx,hy))
                for key in parts:
                    parts[key]=cut(cut(parts[key],cylinder(hx,hy,-1,1.6,10)),nut(hx,hy))
    plate=bridge()
    assembled=dict(parts)
    for i,(x,y,turned) in enumerate(connections,1):
        assembled['E_bridge_'+str(i)]=move(rotate(plate,(0,0,1),90) if turned else plate,x,y)
    report={}
    unique=dict(parts,E_bridge_PRINT_3=plate)
    for name,s in unique.items():
        assert BRepCheck_Analyzer(s).IsValid(),name
        e=TopExp_Explorer(s,TopAbs_SOLID);count=0
        while e.More():count+=1;e.Next()
        assert count==1,(name,count)
        # 主体底脚朝下；压板翻面，凸台朝上，避免悬空打印。
        printable=rotate(s,(1,0,0),180) if name.startswith('E_') else s
        b=bounds(printable);printable=move(printable,*(-b[:3]));size=b[3:]-b[:3]
        assert (size<=250).all(),(name,size)
        export_step(printable,OUT/'STEP'/(name+'.step'))
        BRepMesh_IncrementalMesh(printable,.02,False,.15,True)
        writer=StlAPI_Writer();writer.ASCIIMode=False
        path=OUT/'STL'/(name+'.stl');assert writer.Write(printable,str(path))
        check=mesh_check(path)
        assert abs(check['volume_mm3']/volume(s)-1)<.002
        report[name]=dict(size_mm=size.tolist(),quantity=3 if name.startswith('E_') else 1,
                         solid_valid=True,**check)
        print(name,size,flush=True)
    assembly=TopoDS_Compound();builder=BRep_Builder();builder.MakeCompound(assembly)
    for s in assembled.values():builder.Add(assembly,s)
    export_step(assembly,OUT/'STEP'/'ASSEMBLY_DO_NOT_PRINT.step')
    interference=[]
    items=list(assembled.items())
    for i,(name,s) in enumerate(items):
        for other,t in items[i+1:]:
            overlap=volume(common(s,t));assert overlap<1e-5,(name,other,overlap)
            interference.append(dict(parts=[name,other],overlap_mm3=overlap))
    interior=box(0,0,0,300,300,120)
    assert all(volume(common(s,interior))<1e-5 for s in assembled.values())
    for x,y in holes:
        bore=cylinder(x,y,0,1.59,13)
        assert all(volume(common(s,bore))<1e-5 for s in assembled.values())
    report=dict(parameters=PARAMETERS,parts=report,assembled_size_mm=(bounds(assembly)[3:]-bounds(assembly)[:3]).tolist(),
                interior_clear=True,parts_interference=interference,fastener_count=len(holes),
                hardware='12 x M3x12 screws, 12 x M3 nuts, 12 x 0.5mm washers; check no tip below floor')
    (OUT/'verification.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    return assembled

if __name__=='__main__':
    build()
