'use strict';
// 仅按钮主动发动作；状态轮询、预览和页面载入不控制机构。
const $ = id => document.getElementById(id);
const geometryFields = [
  ['base_radius_mm', '前推零位夹持半径 mm'],
  ['home_grip_z_mm', '升降零位夹持Z mm'],
  ['yaw_zero_deg', '基座X对应PWM角 °'],
  ['yaw_sign', 'PWM增大方向（1或-1）'],
  ['boardX', '棋盘原点基座X mm'],
  ['boardY', '棋盘原点基座Y mm'],
  ['boardZ', '棋盘平面基座Z mm'],
  ['boardYaw', '棋盘X相对基座X °']
];
for (const [id, label] of geometryFields) $('geometry').insertAdjacentHTML('beforeend',
  `<label>${label}<input id="${id}" type="number" step="0.1"></label>`);
const timingNames = {
  camera_latency_seconds: '曝光至读帧',
  feedback_latency_seconds: '姿态反馈传输',
  command_latency_seconds: '控制指令传输',
  encoder_latency_seconds: '编码器反馈接收',
  close_seconds: '闭爪接触耗时'
};
for (const [id, label] of Object.entries(timingNames)) $('timing').insertAdjacentHTML('beforeend',
  `<label>${label}（秒）<input id="${id}" placeholder="至少5个实测数值"></label>`);
for (const [id, label] of [
    ['push', '前推 mm'],
    ['lift', '升降 mm'],
    ['yaw', '回转 °']
  ])
  for (const end of ['min', 'max']) $('bounds').insertAdjacentHTML('beforeend',
    `<label>${label} ${end==='min'?'下界':'上界'}<input id="${id}_${end}" type="number" step="0.1"></label>`);
for (let i = 1; i <= 6; i++) $('materials').insertAdjacentHTML('beforeend',
  `<tr><td>${i}</td>${['top_z_mm','grasp_z_mm','top_radius_mm'].map(k=>`<td><input aria-label="物料${i}${k}" type="number" step="0.1" id="m${i}_${k}"></td>`).join('')}</tr>`
  );
let busy = false,
  freezeId = null,
  showPreview = false,
  hydrated = false,
  lastState = null;

function number(id, allowBlank = false) {
  if ($(id).value.trim() === '') {
    if (allowBlank) return null; // 草稿允许未测值，导出仍由后端严格验收。
    throw Error('请填写：' + $(id).parentElement.textContent);
  }
  const n = Number($(id).value);
  if (!Number.isFinite(n)) throw Error('数值无效');
  return n;
}
async function send(action, data = {}) {
  if (busy) return;
  busy = true;
  buttons();
  $('error').textContent = '';
  try {
    const r = await fetch('/api/action', {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json',
        'X-Calibration-Token': window.calibrationToken
      },
      body: JSON.stringify({
        action,
        ...data
      })
    });
    const d = await r.json();
    if (!r.ok) throw Error(d.error || '请求失败');
  } catch (e) {
    $('error').textContent = e.message;
    busy = false;
    buttons();
  }
}

function buttons() {
  document.querySelectorAll('button:not([data-tab]):not(#trialCancel)').forEach(b => b.disabled = busy);
}

function hydrate(d) {
  const s = d.settings || {};
  for (const [id] of geometryFields)
    if (s[id] !== undefined) $(id).value = s[id];
  if (s.base_board) s.base_board.forEach((v, i) => $(['boardX', 'boardY', 'boardZ', 'boardYaw'][i]).value =
  v);
  const e = d.evidence || {};
  for (const id in timingNames)
    if (e.timing_samples_seconds?.[id]) $(id).value = e.timing_samples_seconds[id].join(',');
  if (e.validated_joint_box) e.validated_joint_box.forEach((r, i) => r.forEach((v, j) => $(['push', 'lift',
    'yaw'
  ][i] + '_' + ['min', 'max'][j]).value = v));
  for (const [i, m] of Object.entries(e.materials || {}))
    for (const [k, v] of Object.entries(m))
      if ($(`m${i}_${k}`)) $(`m${i}_${k}`).value = v;
  $('sweepRecord').value = e.sweep_record || '';
  $('sweepClear').checked = e.sweep_clear_with_material_and_camera === true;
  $('measurementNote').value = e.measurement_note || '';
  $('targetSpeed').value = e.maximum_tested_target_speed_mm_s || '';
  $('trials').value = (e.capture_trials || []).map(r => [r.condition, r.success ? 1 : 0, r.record].join(','))
    .join('\n');
}

function sampleReport(rows, report) {
  const train = rows.filter(row => !row.validation).length;
  const valid = rows.length - train;
  const counts = `训练样本 ${train} 个\n独立验收 ${valid} 个`;
  if (!report) return counts + '\n状态：等待拟合与验收';
  return counts + `\n最大误差 ${report.max_mm.toFixed(3)} mm\n验收：${report.passed ? '通过' : '未通过'}`;
}

async function poll() {
  try {
    const r = await fetch('/api/state');
    if (!r.ok) throw Error('本地服务异常');
    const s = await r.json();
    lastState = s;
    updateWorkflow(s);
    busy = s.busy;
    buttons();
    $('connection').textContent = s.agent_online === true ? 'Jetson在线' : s.agent_online === false ?
      'Jetson离线，可编辑草稿' : 'Jetson尚未连接';
    $('progress').textContent = s.progress || '';
    if (s.error) $('error').textContent = s.error;
    $('pose').textContent = s.pose ? JSON.stringify(s.pose, null, 2) : '尚未读取姿态';
    $('installReadout').textContent = s.pose ? JSON.stringify(s.pose, null, 2) : '尚未读取';
    $('result').textContent = s.result ? JSON.stringify(s.result, null, 2) : '尚未执行操作';
    if (!busy && s.pose?.servo_installation && !s.error) {
      servoPose = s.pose;
      $('servoReadout').textContent = `输出角 ${servoPose.yaw_deg.toFixed(1)}° · PWM ${servoPose.pwm_us} μs\n${servoPose.pose_source}`;
    }
    const d = s.advanced;
    if (!hydrated) {
      hydrate(d);
      hydrated = true;
    }
    const lens = d.lenses.profiles[$('role').value];
    $('lensReport').textContent = `原图 ${lens.size.join(' × ')}\n镜头样本 ${lens.sample_count} 张\n` +
      (lens.lens ? `拟合RMS ${lens.lens.rms.toFixed(3)} px` : '状态：尚未拟合镜头') +
      (lens.device_binding ? '\n设备绑定：已记录' : '\n设备绑定：尚未记录');
    $('handReport').textContent = sampleReport(d.hand, d.reports.hand);
    $('heldReport').textContent = (d.reference ?
      `标准圆心 (${d.reference.center.map(v=>v.toFixed(2)).join(', ')}) px\n回转角 ${d.reference.yaw.toFixed(1)}°\n` :
      '尚未记录标准持料姿态\n') + sampleReport(d.held, d.reports.held);
    for (const kind of ['dynamic', 'held']) $(kind + 'Download').hidden = !d.exports.includes(kind ===
      'dynamic' ? 'dynamic_pick_calibration.json' : 'held_station_calibration.json');
    if (s.result && s.progress === '完成' && !document.getElementById('local').hidden) {
      $('localReport').textContent=JSON.stringify(s.result,null,2);
      if(s.result.local_frame_id && localFrameId !== s.result.local_frame_id) {
        localFrameId=s.result.local_frame_id; $('localMarker').hidden=true;
        $('localU').value='';$('localV').value='';
        $('localImage').src='/advanced.jpg?t='+encodeURIComponent(localFrameId);
      }
    }
    if (s.result?.frame_id && freezeId !== s.result.frame_id) {
      freezeId = s.result.frame_id;
      $('origin').checked = false;
      $('chess').src = '/advanced.jpg?t=' + Date.now();
    }
    if (showPreview && !busy) $('preview').src = '/preview.jpg?native=1&camera=' + $('role').value + '&t=' +
      Date.now();
  } catch (e) {
    $('connection').textContent = '本地服务未连接';
    $('error').textContent = e.message;
  }
  setTimeout(poll, 1200);
}
document.querySelectorAll('[data-tab]').forEach(b => b.onclick = () => document.querySelectorAll(
  'main>section').forEach(s => s.hidden = s.id !== b.dataset.tab));
document.querySelectorAll('[data-action]').forEach(b => b.onclick = () => {
  const a = b.dataset.action;
  if (a === 'lens_reset' && !confirm('清除镜头会使相应标定失效，确认继续？')) return;
  send('advanced_' + a, {
    role: $('role').value,
    reverse: $('reverse').checked,
    origin_confirmed: $('origin').checked,
    frame_id: freezeId,
    validation: $(a.startsWith('held') ? 'heldUse' : 'handUse').value === 'valid',
    actual_mm: [Number($('heldForward').value), Number($('heldLateral').value)]
  });
});
document.querySelectorAll('[data-export]').forEach(b => b.onclick = () => send('advanced_export', {
  kind: b.dataset.export
}));
$('previewButton').onclick = () => showPreview = !showPreview;
$('query').onclick = () => send('motion', {
  motion: 'query',
  value: 0,
  confirmed: false
});
$('move').onclick = () => {
  try {
    if (!$('confirmMotion').checked) throw Error('请先确认本次动作');
    const value = number('motionValue');
    $('confirmMotion').checked = false;
    send('motion', {
      motion: $('motion').value,
      value,
      confirmed: true
    });
  } catch (e) {
    $('error').textContent = e.message;
  }
};
$('saveGeometry').onclick = () => {
  try {
    const settings = Object.fromEntries(geometryFields.slice(0, 4).map(([k]) => [k, number(k)]));
    settings.base_board = ['boardX', 'boardY', 'boardZ', 'boardYaw'].map(id => number(id));
    settings.square_mm = 10;
    send('advanced_configure', {
      settings
    });
  } catch (e) {
    $('error').textContent = e.message;
  }
};
$('saveEvidence').onclick = () => {
  try {
    const e = {
      timing_samples_seconds: {},
      materials: {},
      measurement_note: $('measurementNote').value,
      sweep_record: $('sweepRecord').value,
      sweep_clear_with_material_and_camera: $('sweepClear').checked
    };
    for (const k in timingNames) {
      e.timing_samples_seconds[k] = $(k).value.trim() ? $(k).value.split(/[,，\s]+/).map(Number) : [];
      if (e.timing_samples_seconds[k].some(v => !Number.isFinite(v))) throw Error('时序数值无效');
    }
    e.validated_joint_box = ['push', 'lift', 'yaw'].map(k => ['min', 'max'].map(v => number(k + '_' + v, true)));
    for (let i = 1; i <= 6; i++) e.materials[i] = Object.fromEntries(['top_z_mm', 'grasp_z_mm',
      'top_radius_mm'
    ].map(k => [k, number(`m${i}_${k}`, true)]));
    e.maximum_tested_target_speed_mm_s = number('targetSpeed', true);
    e.capture_trials = $('trials').value.trim().split('\n').filter(Boolean).map(line => {
      const [condition, success, ...record] = line.split(/[,，]/).map(v => v.trim());
      if (!['moving', 'stopped'].includes(condition) || !['0', '1'].includes(success)) throw Error(
        '夹持记录格式：moving或stopped,1或0,记录编号');
      return {
        condition,
        success: success === '1',
        record: record.join(',')
      };
    });
    send('advanced_evidence', {
      evidence: e
    });
  } catch (e) {
    $('error').textContent = e.message;
  }
};
poll();

// 重装调试与原有准备位解耦；读状态/保存记录均不发送移动指令。
let servoPose = null;
let servoRecords = [];
try { const saved = JSON.parse(localStorage.getItem('swust-servo-install') || '[]');
  if (Array.isArray(saved)) servoRecords = saved;
} catch (_) { /* 无有效本地记录时从空表开始。 */ }
function showServoRecords() { $('servoRecords').textContent = JSON.stringify(servoRecords, null, 2); }
showServoRecords();
$('servoQuery').onclick = () => { servoPose = null; send('motion', {motion:'servo_query'}); };
document.querySelectorAll('[data-servo-jog]').forEach(b => b.onclick = () => {
  if (busy) return;
  if (!$('servoConfirm').checked) { $('error').textContent = '请先确认下一步回转空间'; return; }
  $('servoConfirm').checked = false;
  servoPose = null;
  send('motion', {motion:'servo_jog', value:Number(b.dataset.servoJog), confirmed:true});
});
$('servoRecord').onclick = () => {
  const name=$('servoPositionName').value.trim();
  if(!name){$('error').textContent='填写角度用途名称';return;}
  send('advanced_workflow_servo_record',{name});
};
$('servoExport').onclick = () => {
  const blob = new Blob([JSON.stringify({kind:'arm-yaw-installation', applied_to_firmware:false, records:servoRecords}, null, 2)], {type:'application/json'});
  const url = URL.createObjectURL(blob), a = document.createElement('a');
  a.href=url; a.download='机械臂回转角度记录.json'; a.click(); setTimeout(()=>URL.revokeObjectURL(url),1000);
};
// 统一工作流：所有运动必须由一次明确按钮触发；取消请求绕过任务队列。
let placementCode = '';
function workflowAction(name, data={}) { return send('advanced_workflow_'+name, data); }
function confirmed(id) {
  if (!$(id).checked) throw Error('请先确认本次操作');
  $(id).checked=false;
  return true;
}
function workflowClick(id, fn) { $(id).onclick=()=>{try{fn();}catch(e){$('error').textContent=e.message;}}; }
workflowClick('checkSave',()=>workflowAction('mechanical_sample',{
  confirmed:confirmed('checkConfirmed'), measured:['checkRadius','checkHeight','checkYaw'].map(id=>number(id))}));
workflowClick('checkReset',()=>{if(confirm('清除核验并使旧试验和槽位确认失效？'))workflowAction('mechanical_reset');});
workflowClick('trialStart',()=>workflowAction('trial_start',{
  confirmed:confirmed('trialConfirmed'),color:number('trialColor'),condition:$('trialCondition').value}));
workflowClick('trialSave',()=>workflowAction('trial_result',{
  trial_id:$('trialRecordId').value,success:$('trialSuccess').value==='1',record:$('trialRecord').value}));
$('trialCancel').onclick=async()=>{
  try{
    const r=await fetch('/api/action',{method:'POST',headers:{'Content-Type':'application/json','X-Calibration-Token':window.calibrationToken},body:JSON.stringify({action:'advanced_workflow_cancel'})});
    if(!r.ok)throw Error((await r.json()).error);
    $('error').textContent='已请求中止，等待主控收尾；请勿重复启动';
  }catch(e){$('error').textContent='中止请求未送达：'+e.message;}
};
workflowClick('heldAlign',()=>workflowAction('held_align',{confirmed:confirmed('placeConfirmed')}));
workflowClick('placeMove',()=>workflowAction('placement_move',{
  confirmed:confirmed('placeConfirmed'),target:['placePush','placeLift','placeYaw'].map(id=>number(id))}));
workflowClick('trayIndex',()=>send('motion',{motion:'tray_index',value:number('placeSlot'),confirmed:confirmed('placeConfirmed')}));
workflowClick('placeSave',()=>workflowAction('placement_save',{
  confirmed:confirmed('placeConfirmed'),group:$('placeGroup').value,slot:number('placeSlot'),phase:$('trayPhase').value}));
workflowClick('placeExport',()=>workflowAction('placement_export'));
workflowClick('placeDownload',()=>{
  if(!placementCode)throw Error('请先验收并生成放置参数');
  const url=URL.createObjectURL(new Blob([placementCode],{type:'text/plain;charset=utf-8'}));
  const a=document.createElement('a');a.href=url;a.download='placement_parameters.c';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
});
workflowClick('workflowRecover',()=>{if(confirm('确认机构已停稳、读回与实物一致？这不会恢复丢失的机械基准。'))send('motion',{motion:'recover',confirmed:true});});
function updateWorkflow(s) {
  const w=s.advanced.workflow||{};
  $('indexedReport').textContent=JSON.stringify(w.indexed_stops||{},null,2);
  if(w.servo_records){servoRecords=w.servo_records;showServoRecords();}
  $('checkReport').textContent=JSON.stringify(w.mechanical||[],null,2);
  $('trialReport').textContent=JSON.stringify(w.trials||[],null,2);
  $('placeReport').textContent=JSON.stringify(w.placements||{},null,2);
  const select=$('trialRecordId'), old=select.value;
  const ids=(w.trials||[]).filter(r=>r.success===null).map(r=>r.result.trial_id);
  if([...select.options].map(o=>o.value).join()!==ids.join()){
    select.replaceChildren(...ids.map(id=>{const o=document.createElement('option');o.value=id;o.textContent=id;return o;}));
    if(ids.includes(old))select.value=old;
  }
  if(s.result?.code)placementCode=s.result.code;
  $('trialCancel').disabled=false;
}

workflowClick('baseSet',()=>workflowAction('baseline',{push:number('basePush'),lift:number('baseLift'),confirmed:confirmed('baseConfirmed')}));
// 页签深链接只改变显示，不执行任何标定或运动操作。
const initialTab = location.hash.slice(1);
if (['lens','local','hand','held','workflow'].includes(initialTab))
  document.querySelector(`[data-tab="${initialTab}"]`).click();

// 三停位记录只读姿态；移动由现有点动入口显式执行。
for (const [id, action] of [['indexedRecord','indexed_record'],['indexedVerify','indexed_verify']]) {
  workflowClick(id,()=>workflowAction(action,{slot:number('indexedSlot'),
    confirmed:confirmed('indexedConfirmed'),note:$('indexedNote').value}));
}
workflowClick('indexedCheck',()=>workflowAction('indexed_check'));

// 点击坐标按原图尺寸换算，页面缩放不改变标定像素。
let localFrameId=null;
$('localImage').onclick=e=>{
 const img=$('localImage'),rect=img.getBoundingClientRect();
 if(!img.naturalWidth || busy)return;
 const u=(e.clientX-rect.left)*img.naturalWidth/rect.width;
 const v=(e.clientY-rect.top)*img.naturalHeight/rect.height;
 $('localU').value=u.toFixed(2);$('localV').value=v.toFixed(2);
 const marker=$('localMarker');marker.hidden=false;
 marker.style.left=(100*u/img.naturalWidth)+'%';marker.style.top=(100*v/img.naturalHeight)+'%';
};
document.querySelectorAll('[data-local]').forEach(b=>b.onclick=()=>{
 try{
  const action=b.dataset.local;
  const payload={group:$('localGroup').value,frame_id:localFrameId,confirmed:$('localConfirm').checked,validation:$('localUse').value==='valid'};
  if(['point','center','sample'].includes(action))payload.uv=[number('localU'),number('localV')];
  if(action==='point')payload.xy_mm=[number('localX'),number('localY')];
  send('advanced_local_'+action,payload);
 }catch(e){$('error').textContent=e.message;}
});

// 前推/开合独立入口，不复用回转舵机通道；每次只发送一个操作。
let installRecords=[];
try { const rows=JSON.parse(localStorage.getItem('swust-push-grip-install')||'[]');
  if(Array.isArray(rows))installRecords=rows;
} catch (_) { /* 损坏的浏览器记录不作为基准。 */ }
function showInstallRecords(){ $('installRecords').textContent=JSON.stringify(installRecords,null,2); }
showInstallRecords();
document.querySelectorAll('[data-install-query]').forEach(b=>b.onclick=()=>{
  if(!busy)send('motion',{motion:b.dataset.installQuery});
});
workflowClick('installRun',()=>{
  if(busy)return;
  send('motion',{motion:$('installAction').value,value:number('installValue'),confirmed:confirmed('installConfirm')});
});
// 只复用独立前推通道；不受上次选中的夹爪/基准操作影响，也不连发。
document.querySelectorAll('[data-push-step]').forEach((button,index)=>{
  button.id=`pushQuick${index}`;
  workflowClick(button.id,()=>{
    if(busy)return;
    const value=Number(button.dataset.pushStep);
    $('installAction').value='push_jog';$('installValue').value=value;
    send('motion',{motion:'push_jog',value,confirmed:confirmed('installConfirm')});
  });
});
workflowClick('installRecord',()=>{
  const name=$('installName').value.trim(),p=lastState?.pose;
  if(busy || lastState?.error || !name || !p || p.uncertain)throw Error('先读取有效状态并填写用途');
  const grip=Number.isFinite(p.grip_deg),push=p.push_ready && Number.isFinite(p.push_mm);
  if(!grip && !push)throw Error('请先读取前推坐标或夹爪开合角');
  installRecords.push({name,channel:grip?'gripper':'push',value:grip?p.grip_deg:p.push_mm,
    unit:grip?'degree':'mm',pwm_us:grip?p.pwm_us:null,recorded_at:new Date().toISOString(),source:p.pose_source});
  localStorage.setItem('swust-push-grip-install',JSON.stringify(installRecords));showInstallRecords();
});
$('installExport').onclick=()=>{
  const url=URL.createObjectURL(new Blob([JSON.stringify({kind:'push-grip-installation',applied_to_firmware:false,records:installRecords},null,2)],{type:'application/json'}));
  const a=document.createElement('a');a.href=url;a.download='前推与夹爪开合标定记录.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};

// 常用位置用编号发给固件，避免网页另存一套目标角度。
document.querySelectorAll('[data-servo-preset]').forEach(b=>b.onclick=()=>{
  if(busy)return;
  if(!$('servoConfirm').checked){$('error').textContent='请先确认整条回转路径无干涉';return;}
  $('servoConfirm').checked=false;servoPose=null;
  send('motion',{motion:'servo_preset',value:Number(b.dataset.servoPreset),confirmed:true});
});
