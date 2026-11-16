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

