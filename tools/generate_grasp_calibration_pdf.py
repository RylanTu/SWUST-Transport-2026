"""Generate the printable SWUST fiducial camera and gripper calibration kit."""
from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.cidfonts import UnicodeCIDFont
from reportlab.pdfbase.ttfonts import TTFont

ROOT = Path(__file__).resolve().parents[1]
GRID_COLS, GRID_ROWS = 4, 3
TAG_MM, GAP_MM = 30.0, 10.0
BOARD_WIDTH_MM = GRID_COLS*TAG_MM+(GRID_COLS-1)*GAP_MM
BOARD_HEIGHT_MM = GRID_ROWS*TAG_MM+(GRID_ROWS-1)*GAP_MM
DATA_POSITIONS = [(row, col) for row in range(4) for col in range(4)
                  if (row, col) not in ((0, 0), (0, 3), (3, 3), (3, 0))]


def marker_matrix(tag_id):
    cells = [[1 for _ in range(6)] for _ in range(6)]
    inner = [[0 for _ in range(4)] for _ in range(4)]
    inner[0][0] = 1
    bits = [(tag_id >> shift) & 1 for shift in range(5, -1, -1)]
    for (row, col), bit in zip(DATA_POSITIONS, bits+[1-bit for bit in bits]):
        inner[row][col] = bit
    for row in range(4):
        for col in range(4):
            cells[row+1][col+1] = inner[row][col]
    return cells

OUT = ROOT / 'output/pdf/fiducial_calibration_kit.pdf'
FONT = 'STSong-Light'
if Path('C:/Windows/Fonts/simsun.ttc').exists():
    FONT = 'CalibrationCN'
    pdfmetrics.registerFont(TTFont(FONT, 'C:/Windows/Fonts/simsun.ttc', subfontIndex=0))
else:
    pdfmetrics.registerFont(UnicodeCIDFont(FONT))
OUT.parent.mkdir(parents=True, exist_ok=True)
c = canvas.Canvas(str(OUT), pagesize=(297*mm, 210*mm), pageCompression=0)
c.setTitle('SWUST 编码视觉与机械臂标定套件')


def text(x, y, value, size=10, align='left'):
    c.setFont(FONT, size)
    method = {'left': c.drawString, 'center': c.drawCentredString, 'right': c.drawRightString}[align]
    method(x*mm, y*mm, value)


def header(title, subtitle, page, pages=3):
    text(15, 195, title, 19)
    text(15, 184, subtitle, 9)
    text(15, 8, 'SWUST 2026 | A4 横向 | 必须按 100% 实际大小打印，关闭“适合页面”', 9)
    text(281, 8, '%d / %d' % (page, pages), 9, 'right')


def scale_line(x, y, length=100):
    c.setLineWidth(.35*mm)
    c.line(x*mm, y*mm, (x+length)*mm, y*mm)
    for value in range(0, length+1, 10):
        height = 3 if value in (0, length) else 2
        c.line((x+value)*mm, (y-height)*mm, (x+value)*mm, (y+height)*mm)
    text(x+length/2, y-7, '打印后实测：两端必须相距 %d mm' % length, 9, 'center')


def draw_marker(x, y, tag_id, size_mm):
    cells = marker_matrix(tag_id)
    cell = size_mm / 6.0
    c.setFillColorRGB(0, 0, 0)
    for row in range(6):
        for col in range(6):
            if cells[row][col]:
                c.rect((x+col*cell)*mm, (y+(5-row)*cell)*mm,
                       cell*mm, cell*mm, fill=1, stroke=0)


header('01 / 自动相机与地面标定板',
       '编码板规格：4 x 3 标签，单标签 30 mm，标签间白色间隔 10 mm；坐标原点在左下角。', 1)
board_x = (297-BOARD_WIDTH_MM)/2
board_y = 42
c.setFillColorRGB(1, 1, 1)
c.rect((board_x-8)*mm, (board_y-8)*mm, (BOARD_WIDTH_MM+16)*mm,
       (BOARD_HEIGHT_MM+16)*mm, fill=1, stroke=0)
for row in range(GRID_ROWS):
    for col in range(GRID_COLS):
        tag_id = row*GRID_COLS+col
        draw_marker(board_x+col*(TAG_MM+GAP_MM), board_y+row*(TAG_MM+GAP_MM), tag_id, TAG_MM)
c.setStrokeColorRGB(.15, .45, .8)
c.setFillColorRGB(.15, .45, .8)
c.setLineWidth(.5*mm)
c.circle((board_x-5)*mm, (board_y-5)*mm, 2*mm, fill=0, stroke=1)
c.line(board_x*mm, (board_y-5)*mm, (board_x+35)*mm, (board_y-5)*mm)
c.line((board_x-5)*mm, board_y*mm, (board_x-5)*mm, (board_y+35)*mm)
text(board_x+38, board_y-7, 'X 向右', 9)
text(board_x-10, board_y+39, 'Y 向前', 9)
text(board_x-17, board_y-13, '原点', 9)
c.setStrokeColorRGB(0, 0, 0)
c.setFillColorRGB(0, 0, 0)
text(15, 24, '贴到完全平整的硬板上。镜头标定时拿起并改变位置与倾角；地面标定时平放，X/Y 箭头与车身方向一致。', 9)
scale_line(181, 22, 100)
c.showPage()

header('02 / 可移动夹爪对准靶点',
       '沿虚线剪下；靶点放在地面，先在冻结画面点击圆心，再手动将夹爪实际中心对准圆心。', 2)


def draw_target(cx, cy, label):
    c.setStrokeColorRGB(.55, .62, .7)
    c.setDash(2*mm, 1.5*mm)
    c.setLineWidth(.2*mm)
    c.rect((cx-30)*mm, (cy-25)*mm, 60*mm, 50*mm, fill=0, stroke=1)
    c.setDash()
    c.setStrokeColorRGB(0, 0, 0)
    c.setLineWidth(.45*mm)
    c.circle(cx*mm, cy*mm, 20*mm, fill=0, stroke=1)
    c.circle(cx*mm, cy*mm, 4*mm, fill=0, stroke=1)
    c.line((cx-25)*mm, cy*mm, (cx-5)*mm, cy*mm)
    c.line((cx+5)*mm, cy*mm, (cx+25)*mm, cy*mm)
    c.line(cx*mm, (cy-23)*mm, cx*mm, (cy-5)*mm)
    c.line(cx*mm, (cy+5)*mm, cx*mm, (cy+23)*mm)
    text(cx+26, cy+19, label, 9, 'right')


for index, (cx, cy) in enumerate([(48,133),(148.5,133),(249,133),(48,73),(148.5,73),(249,73)], 1):
    draw_target(cx, cy, 'T%d' % index)
text(15, 40, '使用方法：靶点可以逐个移动到近端、远端、左侧、中间和右侧。每次移动后重新冻结并点击圆心。', 9)
text(15, 32, '夹爪遮住中心时，用外圈和四向延长线判断居中；每个位置记录推出软件量与实际旋转角。', 9)
scale_line(181, 22, 100)
c.showPage()

header('03 / 标定步骤与现场记录',
       '需要：本套件、硬平板、直尺或卡尺、已知高度平垫块、胶带、待抓物块和能访问网页的电脑。', 3)
steps = [
    '1. 按 100% 打印前两页，先用尺子验证两条 100 mm 校验线；误差超过 0.5 mm 时重新打印。',
    '2. 将第 1 页完整贴到硬板。启动网页相机，采集 12 至 25 张不同位置、距离和倾角的画面。',
    '3. 每张至少识别 6 个标签；覆盖画面中心、四角和边缘。点击“计算镜头参数”，RMS 应不超过 1.2 px。',
    '4. 将板平放在地面，X 向右、Y 向前；量出板左下原点相对车身原点的 X/Y，填写后自动解算。',
    '5. 地面解算至少识别 6 个标签，最大重投影误差应不超过 2.5 px；保存后不要移动摄像头。',
    '6. 填写物块顶面高度。更换同一平面上的物块高度时只改高度，不需重拍标签板。',
    '7. 剪下第 2 页靶点。每次先冻结并点击圆心，再让夹爪中心对准，记录推出量和实际旋转角。',
    '8. 至少记录 6 个近远左右位置；再分别接触地面和已知高度垫块，记录升降软件量并拟合。',
    '9. 使用未参与拟合的靶点和物块验证；最大实际夹取误差超过 3 mm 时禁止导出比赛固件。',
]
for index, line in enumerate(steps):
    text(15, 169-index*10, line, 10)
text(15, 76, '地面板记录', 12)
text(15, 67, '板原点车身 X ______ mm    板原点车身 Y ______ mm    摄像头高度（解算） ______ mm', 10)
text(15, 58, '镜头 RMS ______ px    地面 RMS ______ mm    地面最大误差 ______ mm    日期 __________', 10)
text(15, 46, '机械臂记录', 12)
text(15, 37, '靶点数量 ______    推出范围 ______ 至 ______ mm    旋转范围 ______ 至 ______ 度', 10)
text(15, 28, '地面接触升降量 ______    垫块高度 ______ mm    垫块接触升降量 ______', 10)
text(15, 19, '相机安装位置、倾角、焦距、分辨率、裁切或标定板打印比例发生变化后，必须重新完成镜头与地面标定。', 9)
c.save()
print(OUT)
