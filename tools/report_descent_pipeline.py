"""汇总本地闭环图像仿真，不访问相机、串口或网络。"""
import html
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'output/descent-pipeline-study-20261106'
SOURCE = ROOT / 'output/contour-tracking-study-20261106'


def main():
    rows = []
    for label, folder in (
        ('不停转', 'continuous-scheduler-aware-pipeline-orbit'),
        ('三个位置间歇停转', 'continuous-scheduler-aware-pipeline-orbit-indexed'),
    ):
        for item in json.loads((SOURCE / folder / 'results.json').read_text(encoding='utf8')):
            rows.append('<tr>' + ''.join('<td>%s</td>' % html.escape(str(value)) for value in (
                label, item['case'], item['result'], item['end_seconds'],
                round(item['final_error_mm'], 3), item['closing_follow_updates'])) + '</tr>')
    content = '''<!doctype html><meta charset="utf-8"><title>动态抓取下降衔接优化</title>
<style>body{max-width:1050px;margin:40px auto;font:17px/1.7 sans-serif;color:#192b3b}table{border-collapse:collapse;width:100%}td,th{border:1px solid #bdccd8;padding:8px}h1,h2{color:#124b72}</style>
<h1>动态抓取：下降衔接与圆周预测对照</h1>
<p>结论：代码与回归测试已补充，但新方案尚未通过所有工况，实验开关默认关闭，未改实车标定和运行模式。</p>
<h2>本次改动</h2><ol>
<li>下降从上一已发送目标继续推进，仍限于反馈附近10mm；避免延迟反馈导致重复发送同一步。发送成功不等于已经执行。</li>
<li>低位退让时保留上次水平终点并抬升，避免旧反馈触发水平回拉。</li>
<li>新增需标定圆心的短时圆周预测，角速度仅由检测观测估计，保留原时效与跳点验收；不把检测点强制投影到标称半径。</li>
<li>记录瞬时对位误差、闭爪请求及拒绝原因，便于区分识别、下降和闭爪阶段。</li></ol>
<h2>图像闭环仿真</h2>
<p>真实识别函数和在线控制代码参与循环；模拟随动相机升降、旋转、前推和渐缩夹口。图像延迟40ms、处理24ms、通信20ms、调度20ms、回转指令上限400°/s。调度对齐后的指令预测时延36ms仅是该模拟器的参数。</p>
<table><tr><th>盘运动</th><th>工况</th><th>结果</th><th>结束秒数</th><th>末端误差mm</th><th>闭合随动包</th></tr>''' + ''.join(rows) + '''</table>
<p>不停转6秒工况是20.04秒任务超时，末端误差不代表闭爪误差，因为没有执行闭爪。间歇6秒红色误差2.10mm，按原2mm标准记为失败。未放宽标准。其余成功仅表示几何代理验收通过。</p>
<p>10秒不停转工况在该初始相位下1.00秒完成几何抓取；原调度对齐但未启用下降流水的对照为10.20秒。这不是全面性能提升比例，也不能外推到任意初始相位。</p>
<h2>测试</h2><p>61项相关Python测试通过；固件动态抓取主机C测试通过（不是MCU固件编译）。在线服务15项中13通过，两个既有持料标定测试仍失败：传感器尺寸旧夹具、坐标映射期望值不一致。本次未修改这些无关模块，也不宣称全工程通过。</p>
<h2>尚未证明的部分</h2><p>真实手眼、圆心和延迟仍须标定。模拟器没有证明夹指接触力、推偏、摩擦、带载舵机响应或可靠持料。6秒不停转和启停边界仍需优化，下一步优先分析观测时序与启停预测，不能靠扩大夹持误差掩盖。</p>
<p>可复现：tools/study_continuous_rotation.py --scheduler-aware --pipeline --orbit；间歇三色追加 --indexed。配置参数仅在仿真内存启用。未连接设备、部署、烧录或提交。</p>'''
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'report.html').write_text(content, encoding='utf8')


if __name__ == '__main__':
    main()
