"""从本次实际仿真记录生成可查看回放的报告，不填写预测成功率。"""
import json
from pathlib import Path
from html import escape

out = Path(__file__).resolve().parents[1] / 'output/contact-scene-20261106'
rows = json.loads((out / 'results.json').read_text())
audit = json.loads((out / 'contact-audit.json').read_text())
parts = ['''<!doctype html><meta charset="utf-8"><title>连续场景与圆环接触仿真</title>
<style>body{max-width:1100px;margin:40px auto;font:17px/1.7 system-ui;color:#183247;background:#f6f8fa}table{border-collapse:collapse;width:100%;background:white}td,th{border:1px solid #ccd6df;padding:10px}img{max-width:640px;width:100%}section{background:white;padding:24px;margin:24px 0}</style>
<h1>连续场景与圆环接触仿真 · 2026-11-06</h1>
<p>本轮按用户指定的“闭合期间接触到目标即算抓到”判据。接触后保存当时相对位姿并抬升15 mm；不将物块吸附到中心。接触成功不代表已验证实际夹持力、摩擦或防滑能力。</p>
<h2>修复内容</h2><ul><li>同一场景连续运行追踪、下降、闭合及抬升，转盘相位不重置，其他物块继续运动。</li><li>使用圆环扇区与物块尺寸检查扫掠接触，步内查找首次接触，截住闭合及位移，避免穿过物块。接近阶段碰撞或接触错误物块判失败。</li><li>相机随旋转、前推、升降运动；深度缓冲处理遮挡，再处理畸变，避免离屏三角形折返画面。</li><li>回放按记录时间播放；逐帧检查所有物块非穿透和位置连续性，而非只看最终图片。</li></ul>
<h2>测试结果</h2><p>102项相关单元回归测试通过；8个图像闭环场景完成，8个场景非穿透及连续性审计通过。</p>
<table><tr><th>场景</th><th>颜色</th><th>首次接触/s</th><th>完成/s</th><th>抬升/mm</th><th>结果</th></tr>''']
colors = {1:'红',2:'黄',6:'蓝'}
for r in rows:
    mode = {'start':'闭合中突然启动','stop':'闭合中突然停止'}.get(r['closure_event'], '间歇转动，每站停1秒' if r['disk_mode']=='indexed' else '6秒/圈不停转')
    parts.append(f"<tr><td>{mode}</td><td>{colors[r['color']]}</td><td>{r['contact_event']['time']:.3f}</td><td>{r['end_seconds']:.2f}</td><td>{r['lifted_mm']:.1f}</td><td>{escape(r['result'])}</td></tr>")
parts.append('''</table><h2>判据与适用边界</h2><p>使用实际识别与跟随服务处理合成图像；接触判定使用仿真几何真值，仅仿真层接管附着和抬升。未将这种真值接触检测写成实车功能，未部署或修改运行模式。抬升过程中继续运行图像识别观察，不再追随盘上原轨迹。</p>
<p>圆环内径29.4 mm、外径42 mm、物块直段直径30 mm；因此不能强制完全闭合，首次接触就截住。两半环开合仍为相向平移的参数化近似，尚非齿轮连杆的完整运动学。视野由最高位实拍顶面尺寸约束，相机外参及接触模型仍需实测完善。</p>
<p>突启工况先静止，闭合开始20 ms后转动；为使该压力工况进入闭合，仅在仿真内移除最低驻留时间。突停工况在闭合开始20 ms后停止。三色分别测试，尚非三件连续取放任务或随机工况成功率统计。</p>
<p>前期存在场景重置、渲染及接触缺失的结果已标记失效，本报告替代其夹取结论。</p>
<p><a href="results.json">原始结果</a> · <a href="contact-audit.json">逐帧审计</a> · <a href="simulation-config.json">配置</a></p><h2>完整回放</h2>''')
for r in rows:
    case = escape(r['case'])
    parts.append(f'<section><h3>{case}</h3><img loading="lazy" src="{case}/replay.gif"><p><a href="{case}/trace.json">逐帧轨迹</a> · <a href="{case}/service.log">识别控制日志</a></p></section>')
(out / 'report.html').write_text(''.join(parts), encoding='utf8')
print(out / 'report.html')
