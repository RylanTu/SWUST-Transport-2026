"""夹爪真实几何对比和轴向投影面积测试。"""
from pathlib import Path
import json
exec(Path('tools/render_nano_enclosure.py').read_text(encoding='utf-8-sig').split('base=load(')[0])
import numpy as np
from vtk.util.numpy_support import vtk_to_numpy
OUT=ROOT/'hardware/mechanical/环形夹爪视野优化Demo-20261016'
old=load(OUT/'原夹爪参考.brep');new=load(OUT/'环形夹爪_视野优化.brep')

def projected_area(s):
    rr=vtk.vtkRenderer();rr.SetBackground(0,0,0)
    aa=actor(s,(1,1,1));aa.GetProperty().LightingOff();rr.AddActor(aa)
    c=rr.GetActiveCamera();c.SetPosition(5,12,-150);c.SetFocalPoint(5,12,-14);c.SetViewUp(0,1,0);c.ParallelProjectionOn();c.SetParallelScale(40)
    w=vtk.vtkRenderWindow();w.SetOffScreenRendering(1);w.SetMultiSamples(0);w.SetSize(1000,1000);w.AddRenderer(rr);w.Render()
    cap=vtk.vtkWindowToImageFilter();cap.SetInput(w);cap.Update()
    pix=vtk_to_numpy(cap.GetOutput().GetPointData().GetScalars());area=float(np.count_nonzero(pix[:,0]>128))*.08**2
    w.Finalize();return area

areas=[projected_area(old),projected_area(new)]
report={'method':'沿局部 Z 轴正投影，80×80 mm 视窗，1000×1000 像素；不是实测相机遮挡率',
        'original_projected_area_mm2':areas[0],'optimized_projected_area_mm2':areas[1],
        'reduction_percent':100*(1-areas[1]/areas[0])}
(OUT/'轴向遮挡对比.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print(report,flush=True)
window=vtk.vtkRenderWindow();window.SetOffScreenRendering(1);window.SetSize(1600,1300)
for i,s in enumerate([old,new,old,new]):
    r=vtk.vtkRenderer();r.SetViewport((i%2)*.5,(1-i//2)*.5,(i%2+1)*.5,(2-i//2)*.5);r.SetBackground(.93,.95,.97)
    r.AddActor(actor(s,(.43,.49,.55) if i%2==0 else (.16,.48,.62)))
    c=r.GetActiveCamera();c.SetViewUp(0,0,-1) if i<2 else c.SetViewUp(0,1,0)
    c.SetPosition(110,-125,-135) if i<2 else c.SetPosition(5,12,-150)
    c.SetFocalPoint(10,10,-40) if i<2 else c.SetFocalPoint(5,12,-14)
    c.ParallelProjectionOn();r.ResetCamera();c.Zoom(.85)
    if i>=2:c.SetParallelScale(40)
    window.AddRenderer(r)
window.Render();cap=vtk.vtkWindowToImageFilter();cap.SetInput(window);cap.Update()
writer=vtk.vtkPNGWriter();writer.SetFileName(str(OUT/'夹爪优化对比.png'));writer.SetInputConnection(cap.GetOutputPort());writer.Write();window.Finalize()
from PIL import Image,ImageDraw,ImageFont
im=Image.open(OUT/'夹爪优化对比.png');d=ImageDraw.Draw(im);font=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',27)
for text,x,y in [('原版',25,20),('优化版',825,20),('原版：沿夹持轴看',25,670),('优化版：沿夹持轴看',825,670)]:d.text((x,y),text,font=font,fill=(35,48,62))
im.save(OUT/'夹爪优化对比.png')
