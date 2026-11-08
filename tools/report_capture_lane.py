"""抓取通道实验回放与原版对照，不连接设备。"""
import json
import argparse
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser();parser.add_argument('--scan',action='store_true');args=parser.parse_args()
OUT=ROOT/'output/dynamic-capture-lane-20261106'
baseline_path=ROOT/'output/dynamic-indexed-loop-20261106/results.json'
if args.scan:
    baseline_path=OUT/'results.json'
    OUT=ROOT/'output/dynamic-active-scan-20261106'
baseline=json.loads(baseline_path.read_text(encoding='utf8'))['cases']
current=json.loads((OUT/'results.json').read_text(encoding='utf8'))['cases']
old={r['case']:r for r in baseline}
rows=[];cards=[];text=[]
for r in current:
    b=old[r['case']]
    before=f"{b['end_seconds']:.2f}s" if b['result']=='geometric_capture' else '未完成'
    after=f"{r['end_seconds']:.2f}s" if r['result']=='geometric_capture' else '未完成'
    label=f"{r['motion_period_seconds']}秒/圈 · { {1:'红',2:'黄',6:'青'}[r['color']]}色"
    rows.append(f"<tr><td>{label}</td><td>{before}</td><td>{after}</td><td>{r['final_error_mm']:.2f}mm</td><td>{r['closure_peak_error_mm']:.2f}mm</td></tr>")
    cards.append(f"<article><h2>{label}</h2><img src='{r['case']}/replay.gif' loading='lazy'><p><a href='{r['case']}/trace.json'>逐帧记录</a> · <a href='{r['case']}/service.log'>实际服务日志</a></p></article>")
    text.append(f"{label} 原版={before} 通道版={after} 末端误差={r['final_error_mm']:.2f}mm 闭合峰值偏心={r['closure_peak_error_mm']:.2f}mm")
notes='''顺时针，每移动120°停1秒。周期6/10秒是纯转动时间，不含停顿。每个颜色是独立任务，起始机构姿态相同，不是连续完成三个物块的总耗时。
使用原始图像检测、曝光姿态匹配和三轴目标协议，新增通道状态机：抬升→右侧返回→等待→追踪→越界重新返回。生产服务已接入，真实配置尚未填入等待位和净空参数，不会擅自使用仿真坐标。
指令角视为真实角。夹口从32mm半径收缩至20mm；材料夹持截面半径20mm，几何容差2mm。上述夹口和接触参数是仿真假设，不代表实测。开始闭合后画面加入简化夹指遮挡，现有服务不再根据被夹指遮挡的画面更新目标，继续最后一次短程截获。
闭合峰值偏心发生在夹口仍张开时，不能直接与闭合末端容差混比。检查每个时刻剩余夹口空间，越界即判几何干涉。未模拟接触推力、摩擦、机构完整碰撞和抬升掉落。
对照使用之前保存的同几何、同顺时针停顿基线；新版还增加了闭合全过程干涉验收，所以不是仅更换策略的纯单变量成功率实验。所有数字都是确定性示例，不是实车精度与成功率。
未改变固件、默认比赛/运动模式、导航路线和补偿，未连接或部署Jetson。'''
if args.scan:
    notes='''本页新版为主动扫视，原版为此前右侧等待通道。
主动扫视在安全高度连续经过右、中、左观察位，移动过程中持续识别，发现可达指定颜色立即交给原Tracker连续确认，启动可见目标不绕行。低位丢失仍必须先抬升。
6组几何夹取均通过，但没有普遍提速：10秒/圈黄色多等一圈。日志显示停顿期间位置误差约0.25~0.32mm，而相邻反馈差分得出的相对速度约11.18mm/s，超过现有10mm/s门槛，因此没有连续稳定下降。不能把这种现象解释为电机最大速度不足，也没有通过放宽容差隐藏它。
''' + notes
(OUT/'结果说明.txt').write_text('\n'.join(text)+'\n\n'+notes,encoding='utf8')
page='''<!doctype html><html lang="zh"><meta charset="utf-8"><title>右侧接入抓取通道</title><style>body{background:#102031;color:#edf4fa;font:16px/1.65 system-ui;max-width:1300px;margin:30px auto;padding:20px}table{width:100%;border-collapse:collapse}td,th{padding:12px;text-align:left;border-bottom:1px solid #456}a{color:#8fd0ff}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(400px,1fr));gap:24px}article{padding:20px;background:#1d3245;border-radius:12px}img{width:100%}pre{white-space:pre-wrap;font:inherit}</style><h1>右侧接入 · 跟随下降 · 抬升返回</h1><p>实际视觉服务驱动的合成画面闭环，包含闭口几何与夹指遮挡示意。</p><table><tr><th>工况</th><th>原版</th><th>通道版</th><th>闭合末端偏心</th><th>闭合期间峰值偏心</th></tr>'''+''.join(rows)+'''</table><details><summary>参数、范围和限制</summary><pre>'''+notes+'''</pre></details><div class="grid">'''+''.join(cards)+'''</div></html>'''
if args.scan:
    page=page.replace('右侧接入 · 跟随下降 · 抬升返回','主动扫视 · 发现即跟随 · 低位抬升重搜').replace('右侧接入抓取通道','主动扫视抓取对照')
(OUT/'回放.html').write_text(page,encoding='utf8')
print('\n'.join(text))
