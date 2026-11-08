"""将离线候选控制器结果画成静态图；仅读取已生成数据，不访问设备。"""
import json
import math
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'output/dynamic-pick-simulation-20261105'
runs = json.loads((OUT / 'simulation-traces.json').read_text(encoding='utf8'))
font_path = 'C:/Windows/Fonts/msyh.ttc'
font = ImageFont.truetype(font_path, 20)
small = ImageFont.truetype(font_path, 16)
title = ImageFont.truetype(font_path, 28)
im = Image.new('RGB', (1200, 820), '#f5f7fa')
d = ImageDraw.Draw(im)
d.text((35, 20), '不停转随动抓取：候选控制策略离线比较', font=title, fill='#17293c')
d.text((35, 62), '简化模型，不是实车成功率；真实相机图像单独复测，未接入动态仿真。', font=font, fill='#526477')
policies = [('pixel_p', '仅中心误差反馈', '#d26b30'), ('feedback_ff', '误差反馈＋速度前馈', '#278a78'), ('circle_ff', '圆周预测＋速度前馈', '#397bc0')]
for col, (policy, label, color) in enumerate(policies):
    x = 35 + col * 390
    d.text((x, 110), label, font=font, fill=color)
    d.text((x, 145), '达夹取几何门槛：通过数 / 6种方向与相位', font=small, fill='#526477')
    d.text((x, 180), '周期 / 延迟      40ms    80ms   120ms', font=small, fill='#17293c')
    for row, period in enumerate((6, 8, 10)):
        y = 215 + row * 37
        d.text((x, y), f'{period}秒 / 圈', font=font, fill='#17293c')
        for j, delay in enumerate((40, 80, 120)):
            selected = [r for r in runs if r['policy'] == policy and r['period'] == period and r['latency_ms'] == delay and r['tau'] == .08 and not r['pause'] and not r['drop']]
            assert len(selected) == 6
            d.text((x + 155 + j * 65, y), f'{sum(r["gate_pass"] for r in selected)}/6', font=font, fill=color)
    case = next(r for r in runs if r['policy'] == policy and r['period'] == 10 and r['latency_ms'] == 40 and r['direction'] == 1 and r['phase'] == 0 and not r['pause'] and not r['drop'])
    d.text((x, 355), '同一示例：10秒/圈，40ms延迟', font=small, fill='#17293c')
    # 误差曲线使用同一时间、误差范围，防止通过不同缩放夸大差异。
    left, top, w, h = x + 35, 400, 300, 200
    d.rectangle((left, top, left+w, top+h), outline='#aab8c5')
    for v in (0, 50, 100, 150, 200):
        yy = top+h-v
        d.text((x, yy-8), str(v), font=small, fill='#526477')
    trace = case['trace']
    pts = [(left + r[0]/24*w, top+h-min(200,r[6])) for r in trace]
    d.line(pts, fill=color, width=2)
    d.text((left, top+h+8), '0                  时间 / 秒                 24', font=small, fill='#526477')
    d.text((x, 375), '工具—目标距离/mm（显示上限200）', font=small, fill='#526477')
    d.text((x, 648), f'结束：{case["time"]:.2f}s；' + ('到达门槛' if case['gate_pass'] else '未触发闭爪'), font=small, fill=color)

for r in runs:
    for row in r['trace']:
        assert all(math.isfinite(row[i]) for i in (0, 1, 2, 3, 4, 5, 6, 8))
        assert 195-1e-6 <= math.hypot(row[1], row[2]) <= 360+1e-6
    if r['gate_pass']:
        assert r['close_error_mm'] is not None and r['close_error_mm'] <= 3
d.text((35, 710), '假设：25Hz观测、执行器时间常数80ms、闭爪60ms；相机外参和伺服动态尚未实测。', font=font, fill='#526477')
d.text((35, 748), '圆周策略使用已知盘心与理想姿态；未模拟指爪接触、夹持力、完整机构碰撞。', font=font, fill='#526477')
im.save(OUT / 'comparison.png')
print('165条轨迹：有限性、径向边界、夹取门槛一致性检查通过。')
