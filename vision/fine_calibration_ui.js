const $=id=>document.getElementById(id);
let state=null,streaming=false,frozenId=null,selected=null,trialId=null,planData=null,frozenCandidates=[],restoredTrial=false;
let thresholdPreviewUrl=null,thresholdPreviewRequest=0,thresholdGeneration=0;
let thresholdRoi=null,thresholdRoiMode=false,thresholdRoiStart=null;
function resetThresholdRoi(){thresholdRoi=null;thresholdRoiMode=false;thresholdRoiStart=null;$('selectThresholdRoi').textContent='框选颜色区域';$('thresholdRoiStatus').textContent='先冻结画面，再框选纯色区域（至少 10×10 像素）';}
let autoPlanTried=false;
const gridAnchors=Array.from({length:40},(_,i)=>({index:i+1,u:64+128*(i%5),v:30+60*Math.floor(i/5),sampled:false,reachable:false}));
const colorNames={'1':'红','2':'黄','3':'蓝','4':'绿','5':'黑','6':'青'};
const defaultCameraHint=$('cameraHint').textContent;
function message(text){const box=$('toast');box.textContent=text;box.style.display='block';clearTimeout(message.timer);message.timer=setTimeout(()=>box.style.display='none',4500)}
async function post(path,data){const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json','X-Calibration-Token':TOKEN},body:JSON.stringify(data)});const body=await response.json();if(!response.ok)throw Error(body.error||'请求失败');return body}
async function attempt(fn){try{await fn();await refresh()}catch(error){message(error.message)}}
function number(id,label){const field=$(id),value=Number(field.value);if(!field.value.trim()||!Number.isFinite(value))throw Error(label+'请输入有效数字');return value}
function integer(id,label,min,max){const value=number(id,label);if(!Number.isInteger(value)||value<min||value>max)throw Error(`${label}须为 ${min}～${max} 的整数毫米`);return value}
function oneDecimal(value){return Math.round(value*10)/10}
async function action(name,value){await post('/api/action',{action:name,...(value===undefined?{}:{value})})}
async function liftJog(direction){if(!state||!Number.isInteger(state.lift_mm))throw Error('先查询主控升降位置');await action('lift_to',state.lift_mm+direction*integer('liftStep','升降步长',1,5))}
async function lateralYaw(direction){const sign=state?.calibration?.height_grasp?.yaw_sign;if(sign!==1&&sign!==-1)throw Error('先保存机械臂旋转方向标定');if(!Number.isFinite(state.yaw_deg))throw Error('先查询主控旋转角');await action('yaw_to',oneDecimal(state.yaw_deg+direction*sign*number('yawStep','旋转步长')))}
function clearSelection(){selected=null;trialId=null;$('selected').textContent='尚未选点';$('detectedColor').textContent='点击物块圆心';$('confirmed').checked=false;$('confirmed').disabled=true}
function nearestCandidate(){if(!selected)return null;const rows=frozenCandidates.map(p=>({p,d:Math.hypot(p.u-selected.u,p.v-selected.v)})).filter(x=>x.d<=35).sort((a,b)=>a.d-b.d);return rows[0]||null}
function showLive(){resetThresholdRoi();frozenId=null;frozenCandidates=[];clearSelection();$('saveFailedFrame').disabled=true;thresholdPreviewRequest++;$('thresholdPreview').removeAttribute('src');$('thresholdPreview').style.display='none';if(thresholdPreviewUrl){URL.revokeObjectURL(thresholdPreviewUrl);thresholdPreviewUrl=null}$('frozen').style.display='none';$('video').style.display=streaming?'block':'none';$('placeholder').style.display=streaming?'none':'block';drawGrid()}
function imageFrame(image){
  const box=image.getBoundingClientRect(),scale=Math.min(box.width/640,box.height/480);
  return {left:box.left+(box.width-640*scale)/2,top:box.top+(box.height-480*scale)/2,width:640*scale,height:480*scale};
}
function drawGrid(){
  const canvas=$('grid'),image=frozenId?$('frozen'):$('video');
  if(image.style.display==='none'||!image.naturalWidth||(!frozenId&&!streaming)){canvas.style.display='none';return}
  const frame=imageFrame(image),parent=$('viewer').getBoundingClientRect();
  if(!frame.width||!frame.height){canvas.style.display='none';return}
  canvas.style.left=(frame.left-parent.left-$('viewer').clientLeft)+'px';canvas.style.top=(frame.top-parent.top-$('viewer').clientTop)+'px';
  canvas.style.width=frame.width+'px';canvas.style.height=frame.height+'px';canvas.style.display='block';
  const ctx=canvas.getContext('2d');ctx.clearRect(0,0,640,480);
  for(const p of planData?.points||gridAnchors){
    ctx.beginPath();ctx.arc(p.u,p.v,p.index===planData?.suggested?10:5,0,Math.PI*2);
    ctx.fillStyle=p.sampled?'#35e19a':p.reachable?'#ffbd5a':'#6b7888';ctx.fill();
    if(p.index===planData?.suggested){ctx.strokeStyle='#60b8ff';ctx.lineWidth=3;ctx.stroke()}
    ctx.font='bold 12px sans-serif';ctx.textAlign='center';ctx.lineWidth=3;ctx.strokeStyle='#070e17';
    ctx.strokeText(String(p.index),p.u,p.v-12);ctx.fillStyle='#fff';ctx.fillText(String(p.index),p.u,p.v-12);ctx.textAlign='start';
  }
  for(const p of frozenCandidates){ctx.beginPath();ctx.arc(p.u,p.v,Math.max(8,Math.min(30,p.r)),0,Math.PI*2);ctx.strokeStyle='#35e19a';ctx.lineWidth=2;ctx.stroke();ctx.fillStyle='#fff';ctx.font='bold 13px sans-serif';ctx.fillText(colorNames[p.color]||'?',Math.min(618,p.u+12),Math.max(16,p.v-12))}
  if(thresholdRoi){ctx.strokeStyle='#ffbd5a';ctx.lineWidth=2;ctx.strokeRect(thresholdRoi.x,thresholdRoi.y,thresholdRoi.width,thresholdRoi.height)}
  if(selected){ctx.beginPath();ctx.arc(selected.u,selected.v,13,0,Math.PI*2);ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.stroke()}
}
function centerPreview(){
  if(!selected)return;
  const hit=nearestCandidate();
  $('detectedColor').textContent=hit?(colorNames[hit.p.color]||'未知')+'色':'未识别（仍可手动试夹）';
  $('selected').textContent=`U ${selected.u} · V ${selected.v} · ${hit?`${colorNames[hit.p.color]||'未知'}色，圆心偏差 ${hit.d.toFixed(1)}px`:'自动未检出'}`;
}
async function loadPlan(){
  autoPlanTried=true;
  planData=await post('/api/calibration',{operation:'fine_plan',height_mm:number('height','顶面高度')});
  $('coverage').textContent=planData.sampled+'/'+planData.reachable+' 可达点（共40点）';
  const next=planData.suggested?planData.points[planData.suggested-1]:null;
  $('nextPoint').textContent=next?`第${next.index}格 U${next.u} V${next.v}`:'已无待采可达格';
  drawGrid();
}
function renderSamples(){
  const rows=state?.calibration?.height_grasp?.fine_grasp_samples||[];
  const circles=state?.calibration?.height_grasp?.material_center_samples||[];
  const byId=new Map(circles.map(row=>[row.id,row]));
  $('sampleCount').textContent=rows.length;
  $('circleStatus').textContent=`圆心样本：${circles.filter(r=>r.status==='matched').length} 命中 / ${circles.length} 确认`;
  $('samples').textContent=rows.length?rows.map((r,i)=>{const c=byId.get(r.id);const found=c?.status==='matched'?`${colorNames[c.color]||'未知'}色，圆心偏差${c.error_px.toFixed(1)}px`:c?.status==='missed'?'自动未检出':c?.status==='wrong_color'?'历史样本颜色不符':'旧样本';const pose=r.push_mm===undefined?'':`  实际推出${Number(r.push_mm).toFixed(1)} 旋转${Number(r.yaw_deg).toFixed(1)}° 夹取下降${r.lift_mm}mm`;return `${String(i+1).padStart(2,'0')}  U${r.u} V${r.v}  高${r.height_mm}${pose}  X修正${(r.actual_x_mm-r.predicted_x_mm).toFixed(1)}  Y修正${(r.actual_y_mm-r.predicted_y_mm).toFixed(1)} mm  ${found}`}).join('\n'):'尚无实测试夹点。';
}
async function refresh(){
  try{
    const response=await fetch('/api/state',{cache:'no-store'});state=await response.json();
    if(!restoredTrial){restoredTrial=true;if(state.fine_trial?.id){trialId=state.fine_trial.id;$('detectedColor').textContent=state.fine_trial.color?(colorNames[state.fine_trial.color]||'未知')+'色':'未识别';$('prediction').textContent=`已恢复本次试夹目标；预测推出 ${state.fine_trial.push_mm} mm、旋转 ${state.fine_trial.yaw_deg}°。手动微调后按当前主控姿态试夹，上提确认后保存实际值。`}}
    $('badge').textContent=state.busy?'动作进行中':state.uncertain?'姿态待确认':'网页已连接';
    $('cameraState').textContent=state.camera;$('cameraHint').textContent=state.recognition_error?'圆心识别报错，仍可冻结并保存画面：'+state.recognition_error:defaultCameraHint;$('version').textContent=state.version||'未查询固件';
    $('job').textContent=state.busy?'执行 '+state.job:'空闲';$('error').textContent=state.error||'';
    $('pushPose').textContent=state.push_mm===null?'?':Number(state.push_mm).toFixed(1);
    $('yawPose').textContent=state.yaw_deg===null?'?':Number(state.yaw_deg).toFixed(1);
    $('liftPose').textContent=state.lift_mm??'?';$('clawPose').textContent=state.claw;
    $('precision').textContent=state.version==='RAW GRAB V7'?'V7：推出 0.1 mm / 旋转 0.1°':'小数动作需要 V7 固件；旧固件只接受整数';
    const verified=Boolean(trialId&&state.fine_trial?.id===trialId&&state.fine_trial.verify_lift_done&&!state.busy);
    $('confirmed').disabled=!verified;if(!verified)$('confirmed').checked=false;
    $('verifyStatus').textContent=verified?`已上提20mm；实际推出 ${Number(state.fine_trial.verify_push_mm).toFixed(1)} mm、旋转 ${Number(state.fine_trial.verify_yaw_deg).toFixed(1)}°，请看实物`:'未完成悬空验证';
    document.querySelectorAll('.right button').forEach(button=>{if(!['loadThreshold','saveThreshold'].includes(button.id))button.disabled=state.busy||state.uncertain&&button.id!=='query'});
    $('record').disabled=state.busy||state.uncertain||!verified;
    renderSamples();
    if(state.camera==='实时预览'&&!streaming){$('video').src='/stream?t='+Date.now();streaming=true;if(!frozenId){$('video').style.display='block';$('placeholder').style.display='none'}}
    else if(state.camera!=='实时预览'&&streaming){$('video').removeAttribute('src');streaming=false;$('video').style.display='none';if(!frozenId)$('placeholder').style.display='block'}
    drawGrid();
    if(streaming&&!planData&&!autoPlanTried)loadPlan().catch(error=>{$('coverage').textContent='40点布局已显示；可达性未计算：'+error.message});
  }catch(error){$('badge').textContent='连接中断';$('error').textContent=error.message}
}
$('startCamera').onclick=()=>attempt(async()=>{await post('/api/vision-mode',{mode:$('thresholdGroup').value});await post('/api/camera',{start:true});if(!planData)await loadPlan()});
$('stopCamera').onclick=()=>attempt(async()=>{await post('/api/camera',{start:false});showLive()});
$('freezeFrame').onclick=()=>attempt(async()=>{const r=await post('/api/calibration',{operation:'freeze'});resetThresholdRoi();frozenId=r.frame_id;frozenCandidates=r.candidates||[];clearSelection();$('video').style.display='none';$('placeholder').style.display='none';$('frozen').src='/snapshot.jpg?t='+Date.now();$('frozen').style.display='block';$('saveFailedFrame').disabled=false;$('captureDownload').style.display='none';$('captureMetadata').style.display='none';$('captureStatus').textContent=r.detection_error?`圆心识别报错：${r.detection_error}。画面已冻结，可保存排查。`:`已冻结；自动检出 ${frozenCandidates.length} 个候选，可直接保存供排查。`;refreshThresholdPreview()});
$('frozen').onload=drawGrid;$('video').onload=drawGrid;$('liveFrame').onclick=()=>attempt(async()=>{await post('/api/calibration',{operation:'fine_clear'});showLive()});
$('frozen').onclick=event=>{if(thresholdRoiMode||!frozenId)return;const r=imageFrame(event.target);if(event.clientX<r.left||event.clientX>r.left+r.width||event.clientY<r.top||event.clientY>r.top+r.height)return;selected={u:Math.max(0,Math.min(639,Math.round((event.clientX-r.left)*640/r.width))),v:Math.max(0,Math.min(479,Math.round((event.clientY-r.top)*480/r.height)))};trialId=null;$('confirmed').checked=false;$('confirmed').disabled=true;centerPreview();drawGrid()};
$('height').onchange=()=>{planData=null;autoPlanTried=false;clearSelection();$('coverage').textContent='高度已变，正在刷新规划';drawGrid()};
$('saveFailedFrame').onclick=()=>attempt(async()=>{if(!frozenId)throw Error('先冻结一帧画面');const r=await post('/api/failure-capture',{frame_id:frozenId,label:$('captureLabel').value,color:nearestCandidate()?.p.color||'',selected});$('captureDownload').href=r.url;$('captureDownload').textContent='下载画面 '+r.filename;$('captureDownload').style.display='inline';$('captureMetadata').href='/captures/'+r.metadata;$('captureMetadata').style.display='inline';$('captureStatus').textContent=`设备已保存：${r.filename}`});
function renderThresholdBands(bands){
  const host=$('thresholdBands');host.innerHTML='';
  bands.forEach((band,index)=>{const row=document.createElement('div');row.className='thresholdGrid';row.style.marginTop='6px';const names=['H 下限','S 下限','V 下限','H 上限','S 上限','V 上限'];
    band[0].concat(band[1]).forEach((value,i)=>{const label=document.createElement('label');label.textContent=`色带${index+1} · ${names[i]}`;
      const slider=document.createElement('input'),input=document.createElement('input');
      slider.type='range';input.type='number';
      for(const field of [slider,input]){field.min='0';field.max=i%3===0?'180':'255';field.step='1';field.value=value;field.setAttribute('aria-label',label.textContent+(field===slider?'滑块':'数值'))}
      input.dataset.thresholdValue='1';input.dataset.band=index;input.dataset.component=i;
      slider.oninput=()=>{input.value=slider.value};
      input.oninput=()=>{const n=Number(input.value);if(input.value.trim()&&Number.isInteger(n)&&n>=0&&n<=Number(input.max))slider.value=n};
      label.append(slider,input);row.append(label)});host.append(row)});
  $('thresholdStatus').textContent=`${colorNames[$('thresholdColor').value]}色当前 ${bands.length} 段 HSV 阈值`;
}
async function loadThreshold(){const generation=++thresholdGeneration;const data=await post('/api/color-threshold',{operation:'get',group:$('thresholdGroup').value,color:$('thresholdColor').value});if(generation!==thresholdGeneration)return;renderThresholdBands(data.bands);refreshThresholdPreview()}
function thresholdValues(){const groups=[...$('thresholdBands').querySelectorAll('.thresholdGrid')];if(!groups.length)throw Error('先读取当前阈值');return groups.map(row=>{const vals=[...row.querySelectorAll('input[data-threshold-value]')].map(input=>{if(!input.value.trim())throw Error('HSV 阈值不能留空');const n=Number(input.value);const max=Number(input.max);if(!Number.isInteger(n)||n<0||n>max)throw Error('HSV 必须是有效整数');return n});const low=vals.slice(0,3),high=vals.slice(3);if(low.some((v,i)=>v>high[i]))throw Error('HSV 下限不能大于上限');return [low,high]})}
async function refreshThresholdPreview(dirty=false){
  const request=++thresholdPreviewRequest;
  if(!frozenId)return;
  try{
    const bands=thresholdValues();
    const response=await fetch('/api/color-preview',{method:'POST',headers:{'Content-Type':'application/json','X-Calibration-Token':TOKEN},body:JSON.stringify({group:$('thresholdGroup').value,color:$('thresholdColor').value,bands})});
    if(!response.ok){const error=await response.json();throw Error(error.error||'预览失败')}
    const blob=await response.blob();if(request!==thresholdPreviewRequest)return;
    const url=URL.createObjectURL(blob);$('thresholdPreview').src=url;$('thresholdPreview').style.display='block';
    if(thresholdPreviewUrl)URL.revokeObjectURL(thresholdPreviewUrl);
    thresholdPreviewUrl=url;$('thresholdStatus').textContent=dirty?'当前输入值的预览，尚未保存':'当前已保存阈值的预览';
  }catch(error){if(request===thresholdPreviewRequest)$('thresholdStatus').textContent=error.message}
}
$('thresholdBands').addEventListener('input',()=>{thresholdGeneration++;thresholdPreviewRequest++;clearTimeout(refreshThresholdPreview.timer);refreshThresholdPreview.timer=setTimeout(()=>refreshThresholdPreview(true),250)});
function thresholdPoint(event){const r=imageFrame($('frozen'));return {x:Math.max(0,Math.min(640,Math.round((event.clientX-r.left)*640/r.width))),y:Math.max(0,Math.min(480,Math.round((event.clientY-r.top)*480/r.height)))}}
$('selectThresholdRoi').onclick=()=>{if(!frozenId){message('先冻结一帧画面');return}thresholdRoiMode=!thresholdRoiMode;$('selectThresholdRoi').textContent=thresholdRoiMode?'退出框选':'框选颜色区域';$('thresholdRoiStatus').textContent=thresholdRoiMode?'在左侧冻结画面拖出纯色区域；框选不会移动机械臂':'已退出框选，可以点击圆心';};
$('frozen').style.touchAction='none';
$('frozen').onpointerdown=event=>{if(!thresholdRoiMode||!frozenId)return;const r=imageFrame($('frozen'));if(event.clientX<r.left||event.clientX>r.left+r.width||event.clientY<r.top||event.clientY>r.top+r.height)return;thresholdGeneration++;thresholdRoiStart=thresholdPoint(event);$('frozen').setPointerCapture(event.pointerId);event.preventDefault()};
function updateThresholdRoi(event){if(!thresholdRoiStart)return;const p=thresholdPoint(event);thresholdRoi={x:Math.min(p.x,thresholdRoiStart.x),y:Math.min(p.y,thresholdRoiStart.y),width:Math.abs(p.x-thresholdRoiStart.x),height:Math.abs(p.y-thresholdRoiStart.y)};drawGrid()}
$('frozen').onpointermove=updateThresholdRoi;
$('frozen').onpointerup=event=>{if(!thresholdRoiStart)return;updateThresholdRoi(event);thresholdRoiStart=null;$('thresholdRoiStatus').textContent=`采样框 ${thresholdRoi.width}×${thresholdRoi.height} 像素；点击自动计算，再检查绿色命中区域`;};
$('frozen').onpointercancel=()=>{thresholdRoiStart=null};
$('autoThreshold').onclick=()=>attempt(async()=>{if(!frozenId||!thresholdRoi||thresholdRoi.width<10||thresholdRoi.height<10)throw Error('先冻结并框选至少 10×10 像素的纯色区域');const generation=++thresholdGeneration,frame=frozenId;$('autoThreshold').disabled=true;try{const r=await post('/api/color-threshold',{operation:'auto',group:$('thresholdGroup').value,color:$('thresholdColor').value,frame_id:frame,roi:thresholdRoi});if(generation!==thresholdGeneration||frame!==frozenId)return;renderThresholdBands(r.bands);await refreshThresholdPreview(true);$('thresholdRoiStatus').textContent=`自动建议：有效像素 ${r.coverage}%，质量 ${r.quality}；尚未保存，可继续拖动滑块`;message('已生成建议阈值；检查预览后再保存')}finally{$('autoThreshold').disabled=false}});
$('thresholdGroup').onchange=()=>attempt(async()=>{thresholdGeneration++;thresholdPreviewRequest++;resetThresholdRoi();await post('/api/vision-mode',{mode:$('thresholdGroup').value});showLive();await loadThreshold();message('用途已切换，请重新冻结画面')});
$('loadThreshold').onclick=()=>attempt(loadThreshold);
$('thresholdColor').onchange=()=>{thresholdPreviewRequest++;resetThresholdRoi();drawGrid();attempt(loadThreshold)};
$('saveThreshold').onclick=()=>attempt(async()=>{const bands=thresholdValues(),group=$('thresholdGroup').value,color=$('thresholdColor').value,generation=++thresholdGeneration;$('saveThreshold').disabled=true;try{const r=await post('/api/color-threshold',{operation:'save',group,color,bands});if(generation===thresholdGeneration){renderThresholdBands(r.bands);refreshThresholdPreview()}message(`${group==='ring'?'圆环':'物块'}${colorNames[r.color]}色 HSV 阈值已保存并立即应用`)}finally{$('saveThreshold').disabled=false}});
$('plan').onclick=()=>attempt(loadPlan);
$('predict').onclick=()=>attempt(async()=>{
  if(!frozenId||!selected)throw Error('先冻结画面并点击物块顶面圆心');
  const r=await post('/api/calibration',{operation:'fine_predict',frame_id:frozenId,...selected,height_mm:number('height','顶面高度')});
  trialId=r.id;$('confirmed').checked=false;$('confirmed').disabled=true;
  $('detectedColor').textContent=r.color?(colorNames[r.color]||'未知')+'色':'未识别（手动点位）';
  $('pushTarget').value=r.push_mm.toFixed(1);$('yawTarget').value=r.yaw_deg.toFixed(1);
  $('prediction').textContent=`识别颜色 ${r.color?(colorNames[r.color]||'未知')+'色':'未识别'}；车身 X ${r.x_mm.toFixed(2)} / Y ${r.y_mm.toFixed(2)} mm；推出 ${r.push_mm.toFixed(1)} mm，旋转 ${r.yaw_deg.toFixed(1)}°，下降 ${r.lift_mm} mm。当前局部修正 X ${r.correction_x_mm.toFixed(1)} / Y ${r.correction_y_mm.toFixed(1)} mm。圆心：${r.center_match.status==='matched'?`自动偏差 ${r.center_match.error_px.toFixed(1)}px`:'自动未检出，使用手动点位'}。`;
});
$('query').onclick=()=>attempt(()=>action('query'));
$('prepare').onclick=()=>attempt(()=>action('prepare'));
$('move').onclick=()=>attempt(async()=>{if(!trialId)throw Error('先选点解算');$('confirmed').checked=false;await action('fine_move',trialId)});
$('grasp').onclick=()=>attempt(async()=>{if(!trialId)throw Error('先选点解算');$('confirmed').checked=false;await action('fine_grasp',trialId)});
$('verify').onclick=()=>attempt(async()=>{if(!trialId)throw Error('先选点解算');$('confirmed').checked=false;await action('fine_verify',trialId)});
$('record').onclick=()=>attempt(async()=>{if(!trialId)throw Error('先选点解算');const r=await post('/api/calibration',{operation:'fine_record',trial_id:trialId,confirmed:$('confirmed').checked});trialId=null;$('confirmed').checked=false;$('prediction').textContent=`已保存第 ${r.sample_count} 点：主控实际推出 ${Number(r.sample.push_mm).toFixed(1)} mm、旋转 ${Number(r.sample.yaw_deg).toFixed(1)}°、夹取下降 ${r.sample.lift_mm} mm；XY 修正 ${r.residual_mm.toFixed(1)} mm。`;if(planData)await loadPlan()});
$('removeLast').onclick=()=>attempt(async()=>{if(!confirm('撤销最后一个实测试夹点？'))return;await post('/api/calibration',{operation:'fine_remove_last'});trialId=null;if(planData)await loadPlan()});
$('pushBack').onclick=()=>attempt(()=>action('push_step',-number('pushStep','推出步长')));
$('pushForward').onclick=()=>attempt(()=>action('push_step',number('pushStep','推出步长')));
$('pushTo').onclick=()=>attempt(()=>action('push_to',number('pushTarget','推出目标')));
$('yawLeft').onclick=()=>attempt(()=>lateralYaw(-1));
$('yawRight').onclick=()=>attempt(()=>lateralYaw(1));
$('yawTo').onclick=()=>attempt(()=>action('yaw_to',number('yawTarget','旋转目标')));
$('liftUp').onclick=()=>attempt(()=>liftJog(-1));
$('liftDown').onclick=()=>attempt(()=>liftJog(1));
$('liftTo').onclick=()=>attempt(()=>action('lift_to',integer('liftTarget','升降目标',0,135)));
$('open').onclick=()=>attempt(()=>action('open'));
$('close').onclick=()=>attempt(()=>action('close'));
$('cancel').onclick=()=>attempt(()=>post('/api/cancel',{}));
window.addEventListener('resize',drawGrid);
new ResizeObserver(drawGrid).observe($('viewer'));
refresh();loadThreshold().catch(error=>message('读取颜色阈值失败：'+error.message));setInterval(refresh,900);
