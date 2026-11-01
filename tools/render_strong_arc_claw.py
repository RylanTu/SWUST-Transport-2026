"""保厚圆弧夹爪真实 CAD 预览，不将同心示意称作实际装配。"""
from pathlib import Path
exec(Path('tools/render_nano_enclosure.py').read_text(encoding='utf-8-sig').split('base=load(')[0])
from PIL import Image,ImageDraw,ImageFont
OUT=ROOT/'hardware/mechanical/保厚圆弧夹爪Demo-20261016'
old=load(ROOT/'hardware/mechanical/环形夹爪视野优化Demo-20261016/原夹爪参考.brep')
new=load(OUT/'保厚圆弧夹爪.brep');other=load(OUT/'另一侧夹爪_同心配合示意.brep');block=load(OUT/'物块尺寸包络.brep')
window=vtk.vtkRenderWindow();window.SetOffScreenRendering(1);window.SetSize(1700,1300)
for i in range(4):
 r=vtk.vtkRenderer();r.SetViewport((i%2)*.5,(1-i//2)*.5,(i%2+1)*.5,(2-i//2)*.5);r.SetBackground(.93,.95,.97)
 if i==0:r.AddActor(actor(old,(.43,.49,.55)))
 else:r.AddActor(actor(new,(.15,.47,.60)))
 if i>=2:
  r.AddActor(actor(other,(.23,.6,.53)))
  r.AddActor(actor(block,(.94,.65,.2),opacity=.65 if i==3 else 1))
 c=r.GetActiveCamera();c.ParallelProjectionOn()
 if i<2:c.SetPosition(110,-125,-135);c.SetFocalPoint(10,10,-40);c.SetViewUp(0,0,-1)
 elif i==2:c.SetPosition(0,2,-180);c.SetFocalPoint(0,2,-20);c.SetViewUp(0,1,0)
 else:c.SetPosition(150,-150,-120);c.SetFocalPoint(0,2,-18);c.SetViewUp(0,0,-1)
 r.ResetCamera();c.Zoom(.8);window.AddRenderer(r)
window.Render();capture=vtk.vtkWindowToImageFilter();capture.SetInput(window);capture.Update()
w=vtk.vtkPNGWriter();w.SetFileName(str(OUT/'结构与夹持示意.png'));w.SetInputConnection(capture.GetOutputPort());w.Write();window.Finalize()
im=Image.open(OUT/'结构与夹持示意.png');d=ImageDraw.Draw(im);f=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',25)
for text,x,y in [('原版',25,20),('保厚120°圆弧版',875,20),('两侧开口夹持示意（非实车闭合姿态）',25,675),('物块包络让位检查',875,675)]:d.text((x,y),text,font=f,fill=(30,46,61))
im.save(OUT/'结构与夹持示意.png')
