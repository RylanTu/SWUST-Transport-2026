"""Actual-size A4 calibration targets and field instructions for the current rig."""
from pathlib import Path
import csv
from reportlab.pdfgen import canvas
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4,landscape
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import SimpleDocTemplate,Paragraph,Spacer,Table,TableStyle,PageBreak
from reportlab.lib.styles import ParagraphStyle

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'output/pdf';OUT.mkdir(parents=True,exist_ok=True)
DATA=ROOT/'output/two-camera-calibration-20261029';DATA.mkdir(parents=True,exist_ok=True)
pdfmetrics.registerFont(TTFont('YaHei','C:/Windows/Fonts/msyh.ttc',subfontIndex=0))
pdfmetrics.registerFont(TTFont('YaHeiBold','C:/Windows/Fonts/msyhbd.ttf'))
INK=colors.HexColor('#142c40');GREY=colors.HexColor('#555555')


def text(c,x,y,s,size=10,bold=False):
    c.setFillColor(INK);c.setFont('YaHeiBold' if bold else 'YaHei',size)
    c.drawString(x*mm,y*mm,s)


def ruler(c,x=18,y=17):
    c.setStrokeColor(colors.black);c.setLineWidth(.2*mm)
    c.line(x*mm,y*mm,(x+100)*mm,y*mm)
    for i in range(11):c.line((x+i*10)*mm,(y-2)*mm,(x+i*10)*mm,(y+(3 if i%5==0 else 1))*mm)
    text(c,x,y-7,'100 mm 校验线（实际大小100%；关闭适应页面）',8)


def footer(c,page,label):
    text(c,155,13,label,8)
    text(c,155,8,'单位mm；黑白打印；纸张贴平；勿覆亮膜',8)
    text(c,276,8,str(page),8)


def targets():
    path=OUT/'calibration_two_cameras_A4_targets.pdf'
    c=canvas.Canvas(str(path),pagesize=landscape(A4));c.setTitle('双相机标定靶纸｜A4原尺寸')
    text(c,16,195,'A｜共用棋盘格：每台相机各标一次',14,True)
    text(c,16,185,'20 mm方格；10列×7行方格；程序填写9列×6行“内角点”。两台相机不能共用内参。',9)
    x0,y0=48.5,36
    c.setFillColor(colors.white);c.rect(x0*mm,y0*mm,200*mm,140*mm,fill=1,stroke=0)
    c.setFillColor(colors.black)
    for row in range(7):
        for col in range(10):
            if (row+col)%2==0:c.rect((x0+col*20)*mm,(y0+row*20)*mm,20*mm,20*mm,fill=1,stroke=0)
    c.setStrokeColor(colors.black);c.setLineWidth(.1*mm);c.rect(x0*mm,y0*mm,200*mm,140*mm,fill=0,stroke=1)
    ruler(c);footer(c,1,'先量5格=100 mm，再采15～25个不同姿态');c.showPage()

    text(c,16,195,'B｜毫米点阵：地面映射 / 固定观察高度验证',14,True)
    text(c,16,185,'点中心间距40 mm；T为拟合点（9个），V为独立验收点（6个）；板中心为(0,0)。',9)
    c.setStrokeColor(colors.HexColor('#aaaaaa'));c.setLineWidth(.12*mm)
    ox,oy=148.5,105
    for y in (-40,0,40):c.line((ox-80)*mm,(oy+y)*mm,(ox+80)*mm,(oy+y)*mm)
    for x in (-80,-40,0,40,80):c.line((ox+x)*mm,(oy-40)*mm,(ox+x)*mm,(oy+40)*mm)
    rows=[];n=0
    for y in (40,0,-40):
        for x in (-80,-40,0,40,80):
            n+=1;role='T' if x in (-80,0,80) else 'V';cx,cy=ox+x,oy+y
            c.setFillColor(colors.black);c.circle(cx*mm,cy*mm,2.5*mm,fill=1,stroke=0)
            text(c,cx-11,cy+6,'%s%02d (%+d,%+d)'%(role,n,x,y),8)
            rows.append(dict(id='%s%02d'%(role,n),x_mm=x,y_mm=y,role='train' if role=='T' else 'validation',u='',v=''))
    c.setStrokeColor(colors.black);c.setLineWidth(.25*mm)
    c.line(ox*mm,oy*mm,(ox+103)*mm,oy*mm);c.line((ox+103)*mm,oy*mm,(ox+99)*mm,(oy+2)*mm)
    c.line(ox*mm,oy*mm,ox*mm,(oy+62)*mm);c.line(ox*mm,(oy+62)*mm,(ox-2)*mm,(oy+58)*mm)
    text(c,ox+106,oy-1,'板X+',9);text(c,ox+3,oy+61,'板Y+',9)
    text(c,20,40,'板坐标不等于底盘/机械臂坐标。三圆时平铺地面；夹爪相机时放到实际物块顶面高度。',9)
    ruler(c);footer(c,2,'V点不参与拟合，留作真实毫米误差验收');c.showPage()
    for name in ('station_floor_points.csv','gripper_observation_plane_points.csv'):
        with (DATA/name).open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.DictWriter(f,fieldnames=['id','x_mm','y_mm','role','u','v']);w.writeheader();w.writerows(rows)

    # Two landscape A4 windows on a 450x210mm master.  The right window begins
    # at master X=153. Join at master X=270: left-page X270 / right-page X117.
    # The join lies between the middle and right targets, not through a ring.
    for index,offset in enumerate((0,153)):
        text(c,16,195,'C%d｜150 mm三圆验证靶 · %s'%(index+1,'左半张' if index==0 else '右半张'),14,True)
        text(c,16,185,('保留左侧：沿本页X=270 mm拼接线裁去右侧。' if index==0 else
                          '保留右侧：沿本页X=117 mm拼接线裁去左侧。'),9)
        text(c,16,174,'相邻圆心150 mm；两端300 mm。圈径40/65/90 mm，此靶不代表比赛计分环。',8)
        c.saveState();clip=c.beginPath();clip.rect(10*mm,38*mm,277*mm,137*mm);c.clipPath(clip,stroke=0)
        c.translate(-offset*mm,0)
        for i,x in enumerate((60,210,360)):
            c.setStrokeColor(colors.black);c.setLineWidth(1*mm)
            for diameter in (40,65,90):c.circle(x*mm,105*mm,diameter/2*mm,fill=0,stroke=1)
            c.setLineWidth(.18*mm);c.line((x-8)*mm,105*mm,(x+8)*mm,105*mm)
            c.line(x*mm,97*mm,x*mm,113*mm)
            text(c,x-10,159,'圆心 %d'%(i+1),10,True)
        c.setStrokeColor(colors.black);c.setLineWidth(.15*mm)
        for a,b in ((60,210),(210,360)):
            c.line(a*mm,48*mm,b*mm,48*mm)
            for x in (a,b):c.line(x*mm,45*mm,x*mm,53*mm)
            text(c,(a+b)/2-9,53,'150 mm',9)
        c.restoreState()
        seam=270-offset
        c.setStrokeColor(GREY);c.setLineWidth(.2*mm);c.setDash(3,3)
        c.line(seam*mm,28*mm,seam*mm,178*mm);c.setDash()
        for y in (31,177):
            c.line((seam-3)*mm,y*mm,(seam+3)*mm,y*mm)
        text(c,seam-20,29,'拼接线 X=%d'%seam,8)
        ruler(c);footer(c,index+3,'几何验证靶；不等同比赛计分环图样');c.showPage()
    text(c,16,195,'D｜夹爪近距小板：棋盘格＋毫米点阵',14,True)
    text(c,16,185,'近距离用10 mm方格：程序仍填9×6内角点；下方点阵间距20 mm，勿与B页40 mm混用。',9)
    x0,y0=98.5,95
    c.setFillColor(colors.black)
    for row in range(7):
        for col in range(10):
            if (row+col)%2==0:c.rect((x0+col*10)*mm,(y0+row*10)*mm,10*mm,10*mm,fill=1,stroke=0)
    c.setStrokeColor(colors.black);c.setLineWidth(.1*mm);c.rect(x0*mm,y0*mm,100*mm,70*mm,fill=0,stroke=1)
    text(c,101,171,'棋盘外框100×70 mm；保持周围留白',8)
    small_rows=[];n=0;ox,oy=148.5,55
    for y in (20,0,-20):
        for x in (-40,-20,0,20,40):
            n+=1;role='T' if x in (-40,0,40) else 'V'
            c.setFillColor(colors.black);c.circle((ox+x)*mm,(oy+y)*mm,1.5*mm,fill=1,stroke=0)
            text(c,ox+x-8,oy+y+4,'%s%02d (%+d,%+d)'%(role,n,x,y),6.8)
            small_rows.append(dict(id='%s%02d'%(role,n),x_mm=x,y_mm=y,role='train' if role=='T' else 'validation',u='',v=''))
    text(c,204,62,'点阵范围80×40 mm',9)
    text(c,204,51,'中心T08=(0,0)',9)
    text(c,204,40,'板X向右，板Y向上',9)
    ruler(c);footer(c,5,'点阵纸面须与实际物块顶面等高');c.showPage()
    with (DATA/'gripper_observation_plane_points.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=['id','x_mm','y_mm','role','u','v']);w.writeheader();w.writerows(small_rows)
    c.save();return path


styles={
 'title':ParagraphStyle('title',fontName='YaHeiBold',fontSize=19,leading=26,textColor=INK,spaceAfter=10),
 'sub':ParagraphStyle('sub',fontName='YaHeiBold',fontSize=12,leading=18,textColor=INK,spaceBefore=9,spaceAfter=5),
 'body':ParagraphStyle('body',fontName='YaHei',fontSize=10,leading=16,wordWrap='CJK',spaceAfter=5),
 'small':ParagraphStyle('small',fontName='YaHei',fontSize=8.4,leading=12,wordWrap='CJK'),
}
def P(s,style='body'):return Paragraph(s,styles[style])
def table(data,widths):
    t=Table([[P(str(v),'small') for v in row] for row in data],colWidths=[w*mm for w in widths],hAlign='LEFT')
    t.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),colors.HexColor('#e9eff3')),('VALIGN',(0,0),(-1,-1),'TOP'),
                          ('GRID',(0,0),(-1,-1),.4,colors.HexColor('#adb9c2')),
                          ('LEFTPADDING',(0,0),(-1,-1),7),('RIGHTPADDING',(0,0),(-1,-1),7),
                          ('TOPPADDING',(0,0),(-1,-1),6),('BOTTOMPADDING',(0,0),(-1,-1),6)]))
    return t


def guide():
    path=OUT/'calibration_two_cameras_A4_guide.pdf';story=[]
    def add(s,style='body'):story.append(P(s,style))
    def page(title):
        if story:story.append(PageBreak())
        add(title,'title')
    page('两套相机标定｜先打印，再按顺序做')
    add('适用：固定三圆相机＋与夹爪一起旋转/升降/前推的随动相机。使用当前真实相机，不复用旧相机参数。')
    add('准备这些物料','sub')
    story.append(table([
        ['物料','数量与要求'],
        ['A4标定靶纸','共5页，横向、单面、黑白、100%实际大小：1大棋盘、2地面点阵、3/4三圆拼接、5夹爪近距小棋盘＋小点阵。'],
        ['平整硬底板','棋盘格约A4大小1块；三圆拼接靶约450×210 mm一块。优先平整PVC/亚克力/硬纸板，避免泡沫板鼓包。'],
        ['测量与固定','钢尺、薄双面胶、纸胶带、细笔、剪刀；推荐游标卡尺。夹爪标定另准备实用物块和等高垫块。'],
        ['动态验证','实际转盘、正式物块；有条件用手机120/240fps录像辅助检查闭合时刻。'],
    ],[33,141]))
    add('打印与贴板','sub')
    add('1. 选择A4横向、实际大小100%，关闭“适合页面/缩放到可打印区域”和双面打印。先只打第1页。')
    add('2. 量横向100 mm校验线和棋盘连续5格，均应为100 mm。钢尺先控制在±0.5 mm；使用卡尺时建议±0.2 mm。不合格先改打印设置，不用软件比例掩盖缩放。')
    add('3. 检查纵向连续5格也为100 mm，排除打印X/Y缩放不同。纸完全贴平，不拉伸、不覆亮膜，贴好后复测。')
    add('两台相机分别做镜头标定','sub')
    add('三圆用第1页20 mm棋盘；夹爪近距离用第5页10 mm小棋盘。程序均填“9×6内角点”，方格尺寸分别填20或10 mm，不要填10×7。三圆使用1920×1080；夹爪使用正式运行的分辨率/裁剪。自动曝光可保留，若有自动对焦先固定焦距。')
    add('每台分别拍20张：正面靠近/适中/稍远6张，向左右/前后倾斜约15°～30°各2张共8张，移到画面四角各1张，再补2张不同姿态。每张棋盘完整、停稳、清晰；相机不拆，移动纸板即可。')
    add('建议验收：重投影RMS≤0.5 px；0.5～1 px补拍并检查纸板；>1 px重做。还要检查单张/画面边缘残差。这个指标不等于抓取或停车误差。阈值为本方案建议，非比赛标准。')
    add('参数分别保存为station_camera、gripper_camera，包含设备路径、分辨率、裁剪、焦距状态。完成去畸变后，下面所有点与目标基准都必须重新在去畸变画面中采集。','small')

    page('01｜固定三圆相机：校正停车位置')
    add('目标：把新相机的像素变化对应到底盘移动，记录含固定安装偏角的标准姿态，并用真实位移验收。三圆不是相机内参标定板。')
    add('步骤1：拼好300 mm验证靶','sub')
    add('第3页沿X=270 mm裁去右侧，第4页沿X=117 mm裁去左侧。保留下来的两块纸在拼接线处对齐，贴到同一块硬板；胶带贴背面。拼接线位于中间圆和右圆之间，不穿圆环。')
    add('复测相邻圆心150 mm、两端300 mm，横向基线应直。该纸是几何验证靶，圆线宽/直径不冒充比赛计分环；最终还要在实际赛场环上验证。')
    add('步骤2：记录真正的标准停车姿态','sub')
    add('把车摆到可正确放料、轮子不压区的位置，确认车身与工位基准平行；保持正常载荷和轮胎落地。固定相机无需掰正。实际三圆或拼接靶要与工位同平面、同朝向，不能随意挪到另一高度。')
    add('取30张新帧，记录三个圆心、中间圆心U/V、连线角度的中位数作为基准。角度目标是该姿态的实测值，不强制为0°；“车水平”本身不证明车身已与工位平行。')
    add('步骤3：标毫米尺度，并测实际轴向','sub')
    add('第2页点阵平铺同一地面，尽量对齐车身方向并用胶带固定。冻结并放大画面，记录9个T点中心用于平面映射；6个V点只做验收。板X/Y是纸板坐标，不能直接当作电机前后/左右。需要时移动整张板扩展工作区域，每次都记录准确板位置。')
    add('底盘分别前后、左右移动实测20 mm并返回；再做正负约3°转向，读取IMU实际变化。每次停稳重拍，分别得到“像素/毫米”和“图像角度/IMU角度”，包括交叉影响与正负号。位移用尺复核，不能把电机命令值直接当作真实值。')
    add('当前测试固件首次到站的10 mm/4°试探可自动估计局部关系，适合启动闭环；它没有纸面毫米独立验收，不能替代本步骤。当前raw像素基准也不能直接用于新去畸变链路。')
    add('步骤4：独立验收，再跑到站','sub')
    add('6个V点：建议平面误差平均≤1 mm、最大≤2 mm；达不到则检查纸张、镜头、点选和地面高度。然后车从前/后/左/右各偏离20～40 mm，另加±3°，共10次回到基准。用纸面坐标/轮边固定标记量实际停车残差，目标≤2 mm、≤0.5°。')
    add('150 mm间距只提供尺度检查，三个共线点不足以单独确定完整二维透视映射。当前单次40 mm、累计240 mm是允许修正范围，不是标定精度，也不表示大范围已验收。','small')

    page('02｜随动夹爪相机：定目标点＋局部比例')
    add('推荐先固定一个观察高度做闭环对准。相机和夹爪一同运动，相对安装关系稳定，无须先做复杂的完整机器人手眼求解；但目标像素、比例、方向和实际抓取仍需验证。')
    add('步骤1：统一观察高度','sub')
    add('用正式物块，固定一种抓取高度。把“最终夹持高度上方20 mm”定为观察高度，记录对应升降软件值。20 mm指相对最终夹持姿态的抬高量，不是把镜头放到离物块20 mm。之后每次对准都先到此高度。')
    add('第5页20 mm小点阵放在等高垫块上，让纸面与物块被识别的顶面等高；覆盖实际观察视野。相机不动，采9个T点、验6个V点。板面高度误差会变成位置误差，先用尺确认高度。若视野足够大可用第2页，但必须改用40 mm坐标，不能混用点表。')
    add('步骤2：用真实夹持建立目标像素','sub')
    add('① 物块放稳，手动微调前推和旋转，让夹爪轻夹物块并确认居中；不要靠大力挤压纠偏。')
    add('② 在不改变前推和旋转的情况下松爪，确认物块没有移动。只升降抬回步骤1的固定观察高度。')
    add('③ 拍30张新帧，识别真实物块顶面圆心，取中位数作为该高度的夹爪目标像素(Ug,Vg)。不要默认画面中心就是夹爪中心，也不要直接用“夹着物块时”的图像代替观察高度图像。')
    add('步骤3：小幅动作测方向和比例','sub')
    add('物块保持不动、升降保持观察高度：前推+5 mm→拍图→退回；旋转+2°→拍图→返回。再做负方向同样动作检查回差。记录每次实际位移/角度和顶面U/V变化，得到“前推、旋转→像素”的2×2局部关系。两轴要同时解算，不能假设前推只改V、旋转只改U。')
    add('先在有效行程的近、中、远3处重复上述小幅试探；均远离机械限位。若工作时旋转跨度大，再补左/中/右3个角度，组成3×3局部参数表。接近物块时使用对应位置的参数，避免一组比例套全行程。')
    add('步骤4：9点实抓验收','sub')
    add('把同一物块依次放在左/中/右、近/中/远9处，各点间距至少为物块最大直径加10 mm；点阵小点不用逐个放大物块，可用尺与纸坐标向外延伸位置。每次从观察高度视觉对准，再沿升降轴下降到夹持高度、闭合、抬起。各点至少2次，建议首次居中成功18/18，实际横向残差≤2 mm。')
    add('若下降过程中物块静止且顶面像素发生明显漂移，是倾斜/偏置造成的视差，不能在不同高度使用同一个目标像素。此时固定预抓高度，或增加高度分层基准；更换物块高度后必须重验。','small')

    page('03｜动态验证、验收与记录')
    add('纸板负责几何与尺度；不停车动态夹取还需要实际转盘和物块验证时间补偿。三圆链路的92 ms不能直接当成动态夹取延迟。')
    add('动态夹取按这个顺序做','sub')
    add('1. 静止9点验收通过后，先做转盘慢速10次，再用正式转速顺/逆转各10次。保持同一观察/夹持高度、曝光方式、网络和夹爪闭合速度；不要同时调整多个参数。')
    add('2. 对齐期间连续更新目标，只使用带时间戳的新帧。系统记录取帧、识别完成、运动/夹紧指令时刻；夹爪真正开始/完成动作需反馈或高帧率录像确认。不能把命令发出当作物块已夹住。')
    add('3. 用纸上的已知毫米坐标校验速度尺度。前馈位移按“目标在夹持平面的速度×剩余执行时间”计算，旋转物块应沿测得轨迹预测。剩余时间要包含升降、运动和闭合阶段，不能只补网络时间。')
    add('4. 如果还没有可靠时间戳，先以实际动态试抓的沿轨迹滞后量调整有效提前量，再用两种方向和不同速度验收。这是经验补偿，不等于已经精确测出了纯系统延迟。建议首轮目标≥19/20成功，再扩展速度、位置和高度。')
    add('建议验收表（不是已达到的实测结果）','sub')
    story.append(table([
        ['项目','建议目标','实际记录'],
        ['镜头内参（两台各自）','重投影RMS≤0.5 px，检查边缘','三圆____ px；夹爪____ px'],
        ['地面/顶面映射','6个V点最大误差≤2 mm','三圆____ mm；夹爪____ mm'],
        ['三圆停车重复性','10次最大残差≤2 mm、≤0.5°','____ mm；____ °'],
        ['静止夹取','9处各2次，18/18居中','____ /18；最差____ mm'],
        ['正式速度动态夹取','顺/逆各10次，目标≥19/20','顺____ /10；逆____ /10'],
    ],[42,71,61]))
    add('每次标定随文件保存','sub')
    add('相机设备路径/分辨率/裁剪、镜头与对焦状态、内参/畸变、平面高度与映射、目标U/V和角度、前推/旋转正负号与局部比例、观察/夹持升降值、回差、独立验收结果。两台相机分别保存。')
    add('重标触发：更换/移动相机、改焦距或裁剪、夹爪安装中心变化。仅拆装后复位也要做验收。工作高度或物块高度变化时，至少重验对应高度的目标点与比例；静态通过不等于动态通过。')
    add('执行状态与依据','sub')
    add('本文件是打印靶纸和操作方案。现有三圆测试为原图像素＋到站局部试探，并非已完成本文全部标定。完成内参/平面标定后，需要把同一坐标链路接入软件并重录基准；夹爪随动标定页面/自动参数表需按本流程对接，不能沿用旧的车身固定相机配置。','small')
    add('规则依据：2026四川智能搬运规则第4页图3，两端圆心距离300 mm。方法参考：OpenCV Camera calibration with square chessboard（棋盘角点、物理方格尺度及重投影检验）。本文的验收阈值和测试次数是针对本车建议，不是官方承诺精度。','small')
    add('<link href="https://docs.opencv.org/4.12.0/dc/d43/tutorial_camera_calibration_square_chess.html" color="#245b80">OpenCV官方标定教程</link>','small')

    def frame(c,doc):
        c.setStrokeColor(colors.HexColor('#b6c4ce'));c.line(18*mm,16*mm,192*mm,16*mm)
        text(c,18,10,'双相机A4标定方案 · 2026-10-29 · 按实物验收，不以拟合分数替代',8)
        text(c,184,10,str(doc.page),8)
    doc=SimpleDocTemplate(str(path),pagesize=A4,rightMargin=18*mm,leftMargin=18*mm,
                          topMargin=17*mm,bottomMargin=23*mm,title='三圆与夹爪随动相机｜操作标定方案')
    doc.build(story,onFirstPage=frame,onLaterPages=frame)
    return path


if __name__=='__main__':
    print(targets());print(guide())
