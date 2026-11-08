"""生成离线圆弧搜索报告，不连接设备。"""
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1]
folder=root/'output/dynamic-continuous-arc-20261106'
data=json.loads((folder/'results.json').read_text(encoding='utf8'))
rows=[]
for c in data['cases']:
    rows.append('<tr><td>{case}</td><td>{result}</td><td>{end_seconds:.2f}s</td><td>{final_error_mm:.2f}mm</td><td>{closing_follow_updates}</td><td><a href="{case}/replay.gif">回放</a></td></tr>'.format(**c))
html='''<!doctype html><meta charset="utf-8"><title>连续圆弧搜索仿真</title>
<style>body{max-width:1100px;margin:40px auto;font:17px sans-serif;line-height:1.7;background:#f5f7fa;color:#142438}td,th{padding:10px;border-bottom:1px solid #ccd}table{border-collapse:collapse}img{max-width:100%}</style>
<h1>移动相机圆弧搜索 → 连续跟随下降 → 闭爪期间跟随</h1>
<p>使用实际视觉服务、识别器与坐标反解，输入为合成相机画面。转盘顺时针，6/10秒为转动一圈的运动时间，另在三个位置各停约1秒。分别测试指定颜色；不是三件依序抓放整流程测试。</p>
<table><tr><th>工况</th><th>几何判定</th><th>耗时</th><th>结束中心误差</th><th>闭合跟随包</th><th>画面</th></tr>'''+''.join(rows)+'''</table>
<h2>验证范围</h2><p>相机随机械臂运动，包含镜头参数、40ms观测延迟、20ms指令延迟及夹指遮挡代理。指令回转角按真实角；前推和升降采用简化速度模型。PC识别耗时单独统计，没有叠加到仿真时钟。固件另以真实C运行头文件执行主机测试。</p>
<p>几何通过不等于真实抓牢：手眼、盘心、夹口和机构动态仍需标定；未模拟摩擦、物块推偏、全机构碰撞和放料动力学。六个初相位案例不是成功率统计。闭爪短时测试仅产生一次中间跟随包，长闭爪连续更新由C测试单独覆盖。</p>
<h2>回归结果</h2><p>新增圆弧/连续控制3项、通道9项、动态状态机15项、画面模拟6项通过。在线服务15项中13项通过；两项既有持料测试因旧分辨率及映射期望不匹配失败，未改动持料逻辑掩盖失败。C主机测试覆盖闭合继续接收、重复请求、失联、取消、PWM超时与时钟回绕。</p>
<img src="cw_10s_color6/replay.gif"><p>未连接设备、部署或生成烧录固件。当前运行模式、底盘路线和补偿保持原样。</p>'''
(folder/'report.html').write_text(html,encoding='utf8')
print(folder/'report.html')
