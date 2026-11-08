"""汇总方法对照与失败案例，独立于硬件运行。"""
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1]
folder=root/'output/contour-tracking-study-20261106'
rows=[]
for r in json.loads((folder/'results.json').read_text(encoding='utf8')):
    rows.append((r['variant'],r,r['variant']))
for variant in ('continuous','plane','continuous-scheduler-aware'):
    for r in json.loads((folder/variant/'results.json').read_text(encoding='utf8')):
        rows.append((variant,r,variant))
table=''.join('<tr><td>'+variant+'</td><td>'+r['case']+'</td><td>'+r['result']+'</td><td>'+str(round(r['end_seconds'],2))+'</td><td><a href="'+path+'/'+r['case']+'/replay.gif">回放</a></td></tr>' for variant,r,path in rows)
html='''<!doctype html><meta charset="utf-8"><title>识别与视觉跟随优化对照</title>
<style>body{max-width:1100px;margin:40px auto;font:17px sans-serif;line-height:1.7;color:#142438}td,th{padding:8px;border-bottom:1px solid #ccc}img{max-width:100%}</style>
<h1>识别与视觉跟随优化对照</h1>
<p>这次没有只调整检测阈值，而是分开比较检测方法、末端反馈外推及执行延迟。所有动态案例使用真实视觉服务和合成画面，未访问硬件。</p>
<h2>方法与证据</h2><p>颜色连通域筛选候选；灰度边缘轮廓拟合生成圆心候选，复用原顶面与周边验收；不符合则回退原Hough。参考<a href="https://docs.opencv.org/4.x/d3/dc0/group__imgproc__shape.html">OpenCV轮廓及椭圆拟合</a>。采用拟合候选并不等于直接把椭圆中心当作任意透视下的圆心。</p>
<p>参考<a href="https://www-sop.inria.fr/members/Patrick.Rives/Publications/ITRA-espiau-chaumette-rives-92.pdf">INRIA视觉伺服论文</a>，图像特征误差可直接参与控制。但本机相机和夹爪一起运动、工具角度依赖PWM估计，直接添加高增益像素PID可能重复纠偏。本轮只实现有界末端外推，未声称完成独立速度前馈或异步控制线程。</p>
<p>稀疏光流适合短时跟踪纹理点，参考<a href="https://docs.opencv.org/2.4.0/modules/video/doc/motion_analysis_and_object_tracking.html">OpenCV Lucas–Kanade接口</a>。当前物块顶面纹理少、边缘会被夹指遮挡，故未采用纯光流替代颜色与几何检测。深度模型缺少标注数据，尚未进行性能对照。</p>
<h2>结果</h2><p>固定24ms处理、40ms取帧、20ms传输及400°/s回转上限。间歇转盘每120°停1秒。旧基线4/6；有界外推5/6；轮廓优先加有界外推6/6。此为单一初相位下六案例，不是成功率统计，不能证明实车可靠。</p>
<p>四幅合成静态图中，三幅轮廓优先约5.8～7.3ms，原方法约11.7～14.9ms；一幅需要回退，变为13.3ms，原为10.7ms。54组历史实拍图/颜色对照，两者各11个检测结果、每组数量一致；整体耗时中位数原11.7ms、新14.0ms。无人工真值，不能据此断言定位精度相同。</p>
<p>不停转压力测试最初两组均超时。平面校正仍未改善抓取完成情况。把模拟器实际调度等待计入指令延迟（由时间网格推导为36ms），10秒/圈通过，6秒/圈仍超时。不能将36ms套用到实车，需测量真实执行链路。</p>
<table><tr><th>方法</th><th>工况</th><th>结果</th><th>秒</th><th>回放</th></tr>'''+table+'''</table>
<h2>交付与边界</h2><p>新示例配置启用contour_first和bounded_tool_prediction；现有配置缺字段时沿用旧逻辑。plane_rectified实验路径默认关闭。原路线、倍率、补偿、工作模式未改。没有部署、编译烧录固件、提交或推送。</p>
<p>56项相关Python回归通过。既有两项持料测试的失败未在本轮消除。未进行真实硬件延迟、全机构碰撞、接触力、摩擦或抓牢验证。相机手眼和安全净空是假设；两种直线轴按简化速度模型执行。持续快速转动问题仍未解决，下一步应重点检查时序一致性与轴速度前馈，不能只靠换检测器。</p>
<p>详细数据：<a href="detector_comparison.json">静态对照</a>、<a href="real_frame_comparison.json">实拍对照</a>、<a href="results.json">间歇转盘结果</a>。</p>'''
(folder/'report.html').write_text(html,encoding='utf8')
print(folder/'report.html')
