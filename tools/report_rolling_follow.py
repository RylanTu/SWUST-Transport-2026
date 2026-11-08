"""从实际输出生成滚动跟随报告，不访问硬件。"""
import html
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'output/rolling-follow-20261106'


def table(rows):
    body=''
    for row in rows:
        values=(row['case'],row['result'],row['end_seconds'],round(row['final_error_mm'],3))
        body+='<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in values)+'</tr>'
    return '<table><tr><th>工况</th><th>结果</th><th>结束时间s</th><th>闭合结束误差mm</th></tr>'+body+'</table>'


def main():
    rows=json.loads((OUT/'all.json').read_text(encoding='utf8'))
    stress=json.loads((OUT/'stress.json').read_text(encoding='utf8'))
    content='''<!doctype html><meta charset="utf-8"><title>6秒不停转动态抓取</title>
<style>body{max-width:1080px;margin:40px auto;font:17px/1.7 sans-serif;color:#243647}h1,h2{color:#165679}table{border-collapse:collapse;width:100%;margin:20px 0}th,td{border:1px solid #bfcbd3;padding:8px}img{max-width:640px;width:100%}.notice{padding:15px;background:#fff0d4}</style>
<h1>6秒/圈不停转：滚动短目标跟随</h1>
<p>原问题已复现：升降到抓取高度、瞬时中心已对齐，却连续拒绝闭爪。原因是上层仍瞄准整个60ms闭合终点，角度变化超过单包3°；底层实际上已支持闭合中继续更新短目标。</p>
<h2>修改</h2><ul><li>已知目标越界后抬升并返回标定入口wait_pose等待，不重新遍历；首次未找到目标仍扫描。保留颜色身份，但清除过期速度估计。</li><li>闭爪首包和后续包统一使用短程截获，保留8mm/1.5mm/3°限制。</li>
<li>预测增加半个有效刷新周期，平衡目标保持期间的前后误差。与通信延迟、回转时间分别计算，不是加大PID增益。</li>
<li>滚动几何验算按配置轴速逐5ms检查夹口余量、关节盒及单包目标；超出仍拒绝。</li>
<li>仿真最终位置验收明确统一为配置的2mm和高度1mm，移除旧兜底3mm/1.5mm；未放宽任何阈值。</li>
<li>搜索/返回时清空上一跟随决策，避免旧日志被误读为新验收。</li></ul>
<h2>不停转及间歇回归</h2>'''+table(rows)+'''
<h2>6秒不停转：初始角与处理时延压力测试</h2>'''+table(stress)+'''
<h2>6秒红色不停转回放</h2><img src="6s_color1_False/replay.gif" alt="相机随动与闭合跟踪仿真">
<p>起始时目标已接近离开近侧窗口，第一次窗口不足以完成下降；最新逻辑返回入口等待再次进入，实际耗时见上表。该耗时包含搜索和等待，不是单次闭爪耗时。</p>
<h2>模型与测试范围</h2><p>使用现有实际识别函数、在线服务、19字节协议量化；合成画面随前推、升降、回转变化。相机内参取本地镜头标定，手眼及圆心仍是假设。图像延迟40ms，通信20ms、执行网格20ms、图像更新40ms；默认处理24ms。轴速为250mm/s、100mm/s、400°/s。预测器不读取物块真值，只用图像观测和提供的轨道标定。</p>
<p>入口等待修改后68项相关Python测试通过；上一轮C动态抓取主机测试通过，本次未改C固件。没有编译MCU固件。两个既有持料标定测试仍未解决，未据此宣称全工程通过。</p>
<p class="notice">不停转已通过所列离线工况；间歇6秒红色和蓝色仍失败，涉及未知启停边界。不能把恒速成功推广到启停场景。rolling_follow默认null，未部署或覆盖实车配置。实际接触力、滑移、夹牢、负载速度、时延抖动和丢包后的效果仍须实车验证。</p>
<p>复现：tools/study_rolling_follow.py --all；tools/study_rolling_follow.py --stress。运行时必须实测刷新周期和轴速，圆周预测还需实测基座坐标中的圆心。不能直接将仿真验证标志用于实车。</p>'''
    (OUT/'report.html').write_text(content,encoding='utf8')


if __name__=='__main__':main()
