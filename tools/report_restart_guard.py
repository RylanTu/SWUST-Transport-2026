"""本地启停窗口仿真报告。"""
import json
from pathlib import Path
from report_rolling_follow import table

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'output/restart-guard-20261106'


def main():
    rows=json.loads((OUT/'all.json').read_text(encoding='utf8'))
    stress=json.loads((OUT/'restart_stress.json').read_text(encoding='utf8'))
    content='''<!doctype html><meta charset="utf-8"><title>间歇启停抓取修复</title>
<style>body{max-width:1050px;margin:36px auto;font:17px/1.7 sans-serif;color:#234}table{border-collapse:collapse;width:100%}td,th{padding:8px;border:1px solid #abc}img{max-width:640px;width:100%}</style>
<h1>间歇启停抓取：闭爪窗口修复</h1>
<p>红色原末端误差2.10mm、蓝色6.29mm：都在停顿结束时闭合。图像年龄与指令延迟使新启动动作尚不可见；蓝色还因停点附近识别抖动反复重置停顿起点。</p>
<p>修改：保留一次停顿的最早起点，未知初始停顿不猜剩余时长；闭合结束加刷新余量须在已验证停顿下限内。小幅识别抖动不刷新起点，目标明显离开停点才退出该停顿。闭爪过程继续识别与短程跟随，未取消2mm验收或增大单包限幅。</p>
<h2>原12工况回归</h2>'''+table(rows)+'''
<h2>停顿时长变化</h2>'''+table(stress)+'''
<p>仿真保护下限统一0.8秒，实际盘分别停0.8、1.2、1.4秒；控制器不读取当前盘状态、相位或剩余停顿真值。0.8秒不是实车测量值，真实部署必须验证下限。</p>
<h2>蓝色修复后回放</h2><img src="6s_color6_indexed/replay.gif">
<p>图像延迟40ms、处理24ms、通信20ms、执行网格20ms，闭合60ms；模型包含相机随三轴移动、原识别函数、限速、短包和夹口渐缩。未证明摩擦、夹持力、真实负载运动和实际抓牢。最初未知停顿可能主动错过一次静止夹取机会，以免在重启边界夹空。</p>
<p>73项相关Python测试通过；本次未改固件、路线或实车配置，未连接设备、部署、编译烧录。两项既有持料标定测试仍未解决，不宣称全工程通过。</p>
<p>复现：tools/study_rolling_follow.py --all；tools/study_rolling_follow.py --restart-stress。</p>'''
    (OUT/'report.html').write_text(content,encoding='utf8')


if __name__=='__main__':main()
