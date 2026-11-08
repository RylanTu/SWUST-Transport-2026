"""生成离线图像闭环报告及本地回放索引，无外部资源。"""
import html
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'output/dynamic-image-loop-20261106'
data=json.loads((OUT/'results.json').read_text(encoding='utf8'))
labels={'stationary':'静止红色物块','moving_10s':'红色，正转10秒/圈',
        'moving_6s':'红色，正转6秒/圈','reverse_10s':'红色，反转10秒/圈',
        'pause_8s':'红色，8秒/圈并停顿后重启','yellow_10s':'黄色，10秒/圈',
        'cyan_10s':'青色，10秒/圈','tilted_10s':'红色，10秒/圈，相机额外倾斜7°'}
outcomes={'geometric_capture':'闭爪时几何条件通过','geometric_miss':'闭爪时几何条件未通过',
          'service_abort':'服务超时/中止','simulation_budget':'达到仿真时长'}
intro='''图像驱动抓取闭环仿真 · 2026-11-06

链路：三维圆台/圆盘投影成1280×960画面 → 原在线服务handle → 原detect/target_circles → 曝光姿态历史 → Tracker → 原command三轴反解 → 原19字节协议 → 模拟执行器 → 下一张画面。
检测器只得到图像、姿态和历史预测；物块真值仅用于渲染和事后评分，不输入检测结果。
按用户要求，回转指令角立即视为真实角度，不添加舵机滞后或死区。

实物依据：圆台底径50/顶径30/高60mm；盘径300mm，物块轨道半径100mm。使用motion_lenses.json中gripper镜头内参与畸变，1280×960。三种外观为红、黄、青，对应当前识别代码1、2、6，青色不可当代码3深蓝。
待实测假设：盘心距基座350mm、盘面高90mm、相机相对工具高160mm、基座零伸长170mm、工具初始高180mm、夹持高120mm。附加7°倾斜是敏感性工况，不声称是实车安装角。
模拟前推/升降速度上限250/100mm/s；图像处理节拍40ms；图像延迟40ms，命令延迟20ms。120fps相机不代表在线遥测/指令也是120Hz。本机检测耗时单独统计，未叠加进虚拟时钟，不能视为实车端到端时延。

边界：复用Python在线算法，未执行STM32 C固件或驱动器内部算法。只模拟单物块搜索/跟随/下降/闭爪末端几何；没有接触力、夹持摩擦、完整指爪遮挡与碰撞、抬升存料和连续三个物块的物理过程。闭爪结束误差≤3mm及高度误差≤1.5mm为仿真评分，不改变生产服务的2mm位置门槛和相对速度门槛。
整体照片只作布局参考；这里生成的画面不是对实际光照、纹理和夹爪外观的精确复刻。标定通过标志只在内存测试夹具中打开，不写实车配置。
'''
lines=[intro,'逐工况结果：']
cards=[]
for r in data['cases']:
    line=f"{labels[r['case']]}：{outcomes[r['result']]}；结束{r['end_seconds']:.2f}s；末端平面误差{r['final_error_mm']:.2f}mm；高度误差{r['final_height_error_mm']:.2f}mm。"
    lines.append(line)
    cards.append(f'<article><h2>{html.escape(labels[r["case"]])}</h2><p>{html.escape(line)}</p><img loading="lazy" src="{r["case"]}/replay.gif"><p><a href="{r["case"]}/trace.json">逐帧数据</a> · <a href="{r["case"]}/service.log">服务日志</a></p></article>')
lines.append('''
诊断与解释：
hold_caller_lines记录当前源文件行号：309无候选；313首次多候选；317关联偏差超限；321跟踪器未形成有效新观测；391反解目标不在关节工作域。258/295为启动/曝光姿态配对等待。源代码SHA256保存在results.json，行号仅对该版本有效。
无候选包含物块不在视野、部分轮廓和算法未检出，不能都称为相机故障。反解超限说明当前方案没有提前选定可抓取的近侧区间。
当前服务没有三位置主动搜索；测试从相同观察位等待/跟踪指定颜色。最终距离很小也可能未满足连续80ms的相对速度与位置条件；不应删掉这些条件掩盖问题。
闭爪后按原协议最后一次目标继续执行，不把理想连续跟随替换进当前算法。

优先改进方向：先在高位构建有视野/可达域约束的主动搜索，维护物块颜色与相位；进入近侧有效区间后锁定目标。再处理下降时圆顶/侧壁轮廓造成的中心偏移，连续验证目标速度；最后检验闭爪短程拦截能否覆盖转盘重启。应新增策略与原版并排对照，而不是只调到某一个例子通过。

测试：tools/test_dynamic_image_loop_sim.py覆盖实际内参、旋转/升降/前推改变画面、空白图不能泄露真值、反转与停顿、协议量化与校验；几何投影/反解自检包含三种姿态。不是实车成功率或完整动力学验证。
未连接Jetson、串口或电机，未编译/烧录，未改生产控制、导航路线及补偿。
复现：tmp/vision-env/Scripts/python.exe tools/dynamic_image_loop_sim.py
报告：tmp/vision-env/Scripts/python.exe tools/report_dynamic_image_loop.py
''')
(OUT/'研究说明.txt').write_text('\n'.join(lines),encoding='utf8')
page='''<!doctype html><html lang="zh"><meta charset="utf-8"><title>图像闭环抓取仿真</title>
<style>body{max-width:1400px;margin:32px auto;padding:0 24px;font:16px/1.65 system-ui;background:#101c29;color:#eef4fa}h1{font-size:32px}p{color:#c3d3e2}a{color:#7cc9ff}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(430px,1fr));gap:24px}article{background:#1a2b3d;padding:20px;border-radius:14px}img{width:100%;border-radius:6px}summary{cursor:pointer}pre{white-space:pre-wrap;font:inherit}h2{font-size:21px}</style>
<h1>实际识别算法驱动的图像闭环仿真</h1><p>指令角＝真实角；使用已保存的夹爪镜头参数。画面由模拟机构姿态重新生成，检测真值不回填给算法。</p>
<p>这是软件图像闭环，不是实车或夹持接触动力学验证。动画包含未成功工况。</p><details><summary>参数来源、范围与限制</summary><pre>'''+html.escape('\n'.join(lines))+'''</pre></details><div class="grid">'''+''.join(cards)+'''</div></html>'''
(OUT/'回放.html').write_text(page,encoding='utf8')
print(OUT/'回放.html')
