from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
pdfmetrics.registerFont(TTFont('CN','C:/Windows/Fonts/msyh.ttc',subfontIndex=0))
p=Path(__file__).resolve().parents[1]/'output/pdf/calibration_rings_v2.pdf'
c=canvas.Canvas(str(p),pagesize=(210*mm,297*mm))
def text(x,y,t,size=11):
 c.setFont('CN',size);c.drawString(x*mm,y*mm,t)
text(18,278,'夹爪相机：静态圆环靶（非比赛尺寸复刻）',15)
text(18,263,'100%实际大小打印；圆环外径60 mm、线宽2 mm。')
text(18,251,'将纸贴平，垫至真实物块识别面高度；固定不动。')
text(18,239,'夹爪对准圆心后退回观察高度；选择黑色并点击圆心。')
c.setLineWidth(2*mm);c.circle(105*mm,167*mm,29*mm)
c.setLineWidth(.2*mm);c.line(100*mm,167*mm,110*mm,167*mm);c.line(105*mm,162*mm,105*mm,172*mm)
text(18,100,'固定观察高度；分别点动前推与旋转，测局部比例。')
text(18,88,'近、中、远分别验收。高度/安装改变后重新标定。')
text(18,76,'比赛三圆直接使用赛道圆环，不需要打印替代。')
c.line(30*mm,40*mm,130*mm,40*mm);text(30,30,'打印后用尺核对：此线100 mm',10)
c.showPage()
text(18,278,'标定准备与验收记录',16)
for y,t in [(260,'物料：本页靶纸、平整硬板、直尺、垫高块、真实物块。'),(247,'三圆：标准停车采样→两平移轴测量（陀螺仪定向）→10次停车验证。'),(234,'夹爪：固定观察高度→同心基准→前推/旋转→9位置各2次。'),(221,'仅用于静态局部对位；动态抓取另测运动目标与时延。'),(208,'记录：观察升降值____ 目标离地高度____ 工作区域____')]:text(18,y,t,10)
for i in range(10):
 y=187-i*14;text(18,y,f'{i+1:02d}  位置______  实测误差mm______  成功/失败______',10)
c.save();print(p)
