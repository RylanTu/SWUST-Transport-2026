"""直接渲染STEP实际实体，不使用生成式产品示意图。"""
import sys
from pathlib import Path
OUT=Path(__file__).resolve().parent
ROOT=next(p for p in OUT.parents if (p/'firmware').is_dir())
sys.path.insert(0,str(ROOT/'tmp/nano-cad-kernel'))
import vtk
from OCP.STEPControl import STEPControl_Reader
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE,TopAbs_SOLID
from OCP.TopoDS import TopoDS
from OCP.TopLoc import TopLoc_Location

def load(path):
    r=STEPControl_Reader();r.ReadFile(str(path));r.TransferRoots();return r.OneShape()

def actor(s,color):
    BRepMesh_IncrementalMesh(s,.08,False,.2,True)
    points=vtk.vtkPoints();cells=vtk.vtkCellArray();e=TopExp_Explorer(s,TopAbs_FACE)
    while e.More():
        face=TopoDS.Face(e.Current());loc=TopLoc_Location();mesh=BRep_Tool.Triangulation_s(face,loc)
        if mesh:
            base=points.GetNumberOfPoints()
            for i in range(1,mesh.NbNodes()+1):
                p=mesh.Node(i).Transformed(loc.Transformation());points.InsertNextPoint(p.X(),p.Y(),p.Z())
            for i in range(1,mesh.NbTriangles()+1):
                cells.InsertNextCell(3)
                for n in mesh.Triangle(i).Get():cells.InsertCellPoint(base+n-1)
        e.Next()
    poly=vtk.vtkPolyData();poly.SetPoints(points);poly.SetPolys(cells)
    mapper=vtk.vtkPolyDataMapper();mapper.SetInputData(poly)
    result=vtk.vtkActor();result.SetMapper(mapper);result.GetProperty().SetColor(*color)
    result.GetProperty().SetInterpolationToFlat()
    return result

shape=load(OUT/'STEP/ASSEMBLY_DO_NOT_PRINT.step')
solids=[];e=TopExp_Explorer(shape,TopAbs_SOLID)
while e.More():solids.append(e.Current());e.Next()
colors=[(.18,.48,.58),(.32,.66,.72),(.2,.45,.64),(.4,.64,.8)]+[(.94,.65,.2)]*3
window=vtk.vtkRenderWindow();window.SetOffScreenRendering(1);window.SetSize(1800,900)
for i in range(2):
    renderer=vtk.vtkRenderer();renderer.SetViewport(i*.5,0,(i+1)*.5,1)
    renderer.SetBackground(.95,.96,.97)
    for s,color in zip(solids,colors):renderer.AddActor(actor(s,color))
    if i==0:
        outline=vtk.vtkCubeSource();outline.SetBounds(0,300,0,300,.2,.5)
        mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(outline.GetOutputPort())
        a=vtk.vtkActor();a.SetMapper(mapper);a.GetProperty().SetRepresentationToWireframe()
        a.GetProperty().SetColor(.48,.53,.57);a.GetProperty().SetLineWidth(2);renderer.AddActor(a)
    title=vtk.vtkTextActor();title.SetInput('300 x 300 mm clear datum | H120' if i==0 else 'External M3 joints | 3 identical bridges')
    title.GetTextProperty().SetFontSize(23);title.GetTextProperty().SetColor(.1,.15,.2);title.SetPosition(24,850)
    renderer.AddActor2D(title)
    camera=renderer.GetActiveCamera();camera.SetFocalPoint(110,110,42)
    camera.SetPosition(*((650,600,520) if i==0 else (-600,-500,500)))
    camera.SetViewUp(0,0,1);camera.ParallelProjectionOn();renderer.ResetCamera();camera.Zoom(.85)
    window.AddRenderer(renderer)
window.Render();capture=vtk.vtkWindowToImageFilter();capture.SetInput(window);capture.Update()
w=vtk.vtkPNGWriter();w.SetFileName(str(OUT/'preview/assembly.png'));w.SetInputConnection(capture.GetOutputPort());w.Write();window.Finalize()
