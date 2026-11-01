"""汇总由Nano实际发起的全量图片流程；区分识别正确与限时可用。"""
import csv,json,statistics
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];D=R/'output/nano-full-e2e-20261017';C=R/'output/full-corpus-20261015'
read=lambda p:json.loads(p.read_text(encoding='utf-8-sig'))
tasks={t['id']:t for t in read(C/'tasks.json')['tasks']};rows=[json.loads(l) for l in (D/'results.jsonl').read_text(encoding='utf-8').splitlines()];qr=read(D/'qr-results.json');budget=read(D/'formal-budget.json');formal_flow=read(D/'formal-flow.json');patches=read(D/'patches.json');summary=[]
assert len(rows)==416*4
names={'nano_cpu':'Nano本地CPU','pc_all':'整图传电脑','pc_roi':'原完整ROI','pc_roi_retry':'完整ROI＋失败光照重搜'}
lines=['# Nano发起的完整历史图片实机链路测试（2026-10-17）','','本轮真实运行于Jetson Nano B01与RTX 5080 Laptop之间，通过192.168.137热点直连HTTP，不使用SSH数据隧道。不接相机、串口，不发送ready，不控制车辆。输入是Jetson原保存目录中的图片。','','覆盖物块138个任务、三圆粗定位246个任务、同帧精定位32组，另测试258张二维码和2张单环原像素裁片。共659个历史文件中1个为空文件，其余全部覆盖。','','## 同轮分工对照','','计时在Nano端，从内存中的原始保存图进入处理开始，覆盖该模式的校正/缩放、编码、真实Wi-Fi、电脑识别与结果返回；不含读盘、拍摄、机械动作。保存的已校正图和精定位图对不重复校正。所有模式统一1线程便于对照；物块/粗定位每例1次、精定位每例3次取中位数。跨任务均值和P95不是连续新帧的统计。正式4线程另测见后文。','','原ROI和重搜版使用同一隔离电脑服务。物块/粗定位路径完全相同，重搜版这两部分直接引用原ROI测量，并非重复测量。40秒仅为离线收集完整结果的计时预算，不是修改正式超时。','','|任务|分工|均值ms|P95 ms|参考通过|中心输出|错误|超过300ms任务|','|---|---|---:|---:|---:|---:|---:|---:|']
for kind,label,denom in (('material','物块',37),('station','三圆粗定位',5),('fine','精定位',12)):
 for mode in names:
  a=[r for r in rows if r['kind']==kind and r['mode']==mode];ok=[r for r in a if r['status']=='ok'];times=[r['median_ms'] for r in ok];lab=[r for r in ok if 'passed'in r and r.get('reference')!='user_selected_approximate'];errors=len(a)-len(ok);s=dict(kind=kind,mode=mode,cases=len(a),errors=errors,mean_ms=statistics.mean(times) if times else None,p95_ms=float(np.percentile(times,95)) if times else None,passed=sum(r['passed'] for r in lab),reference_cases=denom,centers=sum(r['center_output'] for r in ok),over_300=sum(r['median_ms']>300 for r in ok),aliases=sum(r.get('measured') is False for r in a));summary.append(s)
  lines.append(f"|{label}|{names[mode]}|{s['mean_ms']:.1f}|{s['p95_ms']:.1f}|{s['passed']}/{denom}|{s['centers']}/{len(a)}|{errors}|{s['over_300']}|")
lines+=['','参考是37个物块历史人工标注、5个人工三圆中心、12个人工复核的精定位外环轮廓。非空输出不是准确率，其余无真值图片不算入参考通过率。最早算法和纯GPU数值实验已在上一轮完整电脑回放中单独比较，本表仅比较本轮实际Nano执行/网络流程。','','## 完整ROI修改的逐图差异','']
by={(r['id'],r['mode']):r for r in rows};fine=[r for r in rows if r['kind']=='fine' and r['mode']=='pc_roi_retry'];old=[by[(r['id'],'pc_roi')] for r in fine];same=sum(r.get('result')==o.get('result') for r,o in zip(fine,old));recovered=[r['id'] for r,o in zip(fine,old) if r.get('result') and not o.get('result')];differences=[r['id'] for r,o in zip(fine,old) if r.get('result') and o.get('result') and r['result']!=o['result']];lines+=[f'32组中逐项相同{same}组；新增输出{recovered}；原有输出变动{differences}。']
lines+=['','## 正式4线程的完整计算分工复核','','以下384个任务由Nano执行候选选择、颜色掩膜及最终区域验收，电脑仅执行正式detector；三圆使用正式station RPC。不是把整个物块流程搬到电脑。每例1次，使用40秒测量预算收集完整输出，另列超过300ms任务数。','','|任务|均值ms|P95 ms|参考通过|超过300ms/全部|远程请求数|错误|','|---|---:|---:|---:|---:|---:|---:|']
for f in formal_flow['summary']:lines.append(f"|{f['kind']}|{f['mean_ms']:.1f}|{f['p95_ms']:.1f}|{f['passed']}/{f['labeled']}|{f['over_300']}/{f['cases']}|{f['requests']}|{f['errors']}|")
lines+=['','这里的超过300ms是完整流水线耗时统计，未在中途强制丢弃；不能当成正式时限下都能得到可动作坐标。物块负例也需要处理时间，不能只统计能找到目标的图片。','','## 正式4线程与300ms帧龄限制','','两阶段原像素ROI完全沿用正式客户端，原始灰度无损传输；32组每条件3次，共96次。宽松预算用于统计完整端到端耗时；300ms条件使用timeout=0.5秒、max_age=0.3秒。这里直接测infer的及时有效回复，不把超时后本地回退算作远端成功。也没有相机持续采集或串口动作链。','','|条件|有效返回/运行次数|超时/异常|人工参考通过/运行次数|均值ms（各图中位数）|P95 ms|','|---|---:|---:|---:|---:|---:|']
for b in budget['summary']:lines.append(f"|{b['mode']}|{b['valid_runs']}/{b['runs']}|{b['timeout_runs']}|{b['passed_labeled_runs']}/{b['labeled_runs']}|{b['mean_case_median_ms']:.1f}|{b['p95_case_median_ms']:.1f}|")
lines+=['','超时条件的耗时包含失败返回，不能把更短的失败时间解释为提速。保存图不覆盖相机曝光/读取以及生成保存图前的校正成本；实际运动目标还需要现场连续帧验证。','','## 二维码实际流程（258张，各模式1次）','','|分工|均值ms|P95 ms|任务码完全匹配|错误|','|---|---:|---:|---:|---:|']
for q in qr['summary']:lines.append(f"|{q['mode']}|{q['mean_ms']:.1f}|{q['p95_ms']:.1f}|{q['passed']}/{q['cases']}|{q['errors']}|")
lines+=['','电脑CUDA增强只在原解码失败后使用，ZBar解码仍在CPU。二维码按保存元数据中的完整任务码逐一核对。','','## 两张单环裁片Nano原拟合','','|裁片|中位ms|边缘证据通过|','|---|---:|---:|']
for p in patches:lines.append(f"|{Path(p['path']).name}|{p['median_ms']:.1f}|{p['accepted']}|")
lines+=['','单环裁片不等于确认三圆身份。所有测试均在隔离目录和端口，未重启或替换正式服务。','','逐任务三次/单次耗时及输出见results.jsonl，限时逐次结果见formal-budget.json，扫码逐张结果见qr-results.json。']
(D/'实机链路测试报告.md').write_text('\n'.join(lines)+'\n',encoding='utf-8');(D/'summary-reviewed.json').write_text(json.dumps(dict(summary=summary,recovered=recovered,unchanged=same,changed= differences),indent=2),encoding='utf-8')
with (D/'per-case.csv').open('w',encoding='utf-8-sig',newline='') as f:
 fields=['id','kind','mode','status','median_ms','passed','error_px','center_output','alias_of','result'];w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader()
 for row in rows:w.writerow(dict(row,result=json.dumps(row.get('result'))))
print(json.dumps(dict(summary=summary,budget=budget['summary'],formal_flow=formal_flow['summary'],qr=qr['summary'],recovered=recovered),indent=2))
