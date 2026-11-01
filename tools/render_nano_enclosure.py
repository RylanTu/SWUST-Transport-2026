"""用真实 CAD 三角网格生成预览，无生成式示意图。"""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tmp/nano-cad-kernel'))
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.TopoDS import TopoDS,TopoDS_Shape
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE,TopAbs_SOLID
from OCP.TopLoc import TopLoc_Location
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
import vtk
OUT=ROOT/'hardware/mechanical/JetsonNano紧凑外壳Demo-底座包边版-20261016'
def load(path):
    s=TopoDS_Shape();assert BRepTools.Read_s(s,str(path),BRep_Builder());return s
def actor(s,color,offset=(0,0,0),opacity=1):
    BRepMesh_IncrementalMesh(s,.18,False,.4,True)
    points=vtk.vtkPoints();cells=vtk.vtkCellArray();e=TopExp_Explorer(s,TopAbs_FACE)
    while e.More():
        f=TopoDS.Face(e.Current());loc=TopLoc_Location();mesh=BRep_Tool.Triangulation_s(f,loc)
        if mesh is not None:
            start=points.GetNumberOfPoints()
            for i in range(1,mesh.NbNodes()+1):
                p=mesh.Node(i).Transformed(loc.Transformation());points.InsertNextPoint(p.X(),p.Y(),p.Z())
            for i in range(1,mesh.NbTriangles()+1):
                a,b,c=mesh.Triangle(i).Get();cells.InsertNextCell(3)
                for n in (a,b,c):cells.InsertCellPoint(start+n-1)
        e.Next()
    poly=vtk.vtkPolyData();poly.SetPoints(points);poly.SetPolys(cells)
    normals=vtk.vtkPolyDataNormals();normals.SetInputData(poly);normals.SetFeatureAngle(45)
    mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(normals.GetOutputPort())
    a=vtk.vtkActor();a.SetMapper(mapper);a.SetPosition(*offset)
    p=a.GetProperty();p.SetColor(*color);p.SetOpacity(opacity);p.SetSpecular(.25);p.SetSpecularPower(30)
    return a
base=load(OUT/'生成件/底座.brep');lid=load(OUT/'生成件/上盖.brep');board=load(OUT/'参考模型/JetsonNano参考.brep')
board_actors=[];e=TopExp_Explorer(board,TopAbs_SOLID)
while e.More():
    s=TopoDS.Solid(e.Current());g=GProp_GProps();BRepGProp.VolumeProperties_s(s,g)
    if g.Mass()>15:
        bounds=Bnd_Box();BRepBndLib.AddOptimal_s(s,bounds,False,False)
        lo,hi=bounds.CornerMin(),bounds.CornerMax()
        color=(.25,.48,.32) if hi.Z()-lo.Z()<3 and hi.X()-lo.X()>30 else (.47,.49,.51)
        board_actors.append(actor(s,color))
    e.Next()
for exploded in [False,True]:
    renderer=vtk.vtkRenderer();renderer.SetBackground(.93,.95,.97)
    renderer.AddActor(actor(base,(.13,.25,.32)))
    dz=45 if exploded else 0
    renderer.AddActor(actor(lid,(.24,.40,.49),(0,0,dz)))
    for a in board_actors:renderer.AddActor(a)
    for x in [2.5,89.5]:
        for r,z,h,col in [(3.2,28,9,(.72,.56,.23)),(4.6,36,11,(.06,.07,.08)),(3.5,47,68,(.06,.07,.08))]:
            source=vtk.vtkCylinderSource();source.SetRadius(r);source.SetHeight(h);source.SetResolution(40)
            mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(source.GetOutputPort())
            a=vtk.vtkActor();a.SetMapper(mapper);a.RotateX(90);a.SetPosition(x,56,z+h/2+dz);a.GetProperty().SetColor(*col);renderer.AddActor(a)
    camera=renderer.GetActiveCamera();camera.SetPosition(205,-245,195 if not exploded else 235)
    camera.SetFocalPoint(46,20,45 if not exploded else 65);camera.SetViewUp(0,0,1);camera.ParallelProjectionOn()
    renderer.ResetCamera();camera.Zoom(.88)
    window=vtk.vtkRenderWindow();window.SetOffScreenRendering(1);window.SetSize(1500,1200);window.AddRenderer(renderer);window.SetMultiSamples(4);window.Render()
    screenshot=vtk.vtkWindowToImageFilter();screenshot.SetInput(window);screenshot.Update()
    writer=vtk.vtkPNGWriter();writer.SetFileName(str(OUT/('爆炸预览.png' if exploded else '装配预览.png')));writer.SetInputConnection(screenshot.GetOutputPort());writer.Write();window.Finalize()
    print('RENDER',exploded,flush=True)

# 单独展示底部螺母槽和上盖内侧的两处螺母座，便于检查装配方式。
window=vtk.vtkRenderWindow();window.SetOffScreenRendering(1);window.SetSize(1800,900)
for i,s in enumerate([base,lid]):
    r=vtk.vtkRenderer();r.SetViewport(i*.5,0,(i+1)*.5,1);r.SetBackground(.93,.95,.97)
    r.AddActor(actor(s,(.24,.40,.49)))
    c=r.GetActiveCamera();c.SetPosition(155,200,-155);c.SetFocalPoint(46,20,10);c.SetViewUp(0,1,0);c.ParallelProjectionOn()
    r.ResetCamera();c.Zoom(.95);window.AddRenderer(r)
window.Render();capture=vtk.vtkWindowToImageFilter();capture.SetInput(window);capture.Update()
writer=vtk.vtkPNGWriter();writer.SetFileName(str(OUT/'螺孔细节.png'));writer.SetInputConnection(capture.GetOutputPort());writer.Write();window.Finalize()



