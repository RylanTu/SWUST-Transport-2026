const $=id=>document.getElementById(id);
let state=null,streaming=false,frozenId=null,selected=null,trialId=null,planData=null;
function message(text){const box=$('toast');box.textContent=text;box.style.display='block';clearTimeout(message.timer);message.timer=setTimeout(()=>box.style.display='none',4500)}
async function post(path,data){const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json','X-Calibration-Token':TOKEN},body:JSON.stringify(data)});const body=await response.json();if(!response.ok)throw Error(body.error||'请求失败');return body}
async function attempt(fn){try{await fn();await refresh()}catch(error){message(error.message)}}
function number(id,label){const field=$(id),value=Number(field.value);if(!field.value.trim()||!Number.isFinite(value))throw Error(label+'请输入有效数字');return value}
function oneDecimal(value){return Math.round(value*10)/10}
async function action(name,value){await post('/api/action',{action:name,...(value===undefined?{}:{value})})}
function clearSelection(){selected=null;trialId=null;$('selected').textContent='尚未选点';$('confirmed').checked=false;$('confirmed').disabled=true}
function showLive(){frozenId=null;clearSelection();$('frozen').style.display='none';$('grid').style.display='none';$('video').style.display=streaming?'block':'none';$('placeholder').style.display=streaming?'none':'block'}
function drawGrid(){
  const canvas=$('grid'),image=$('frozen');
  if(!planData||!frozenId||image.style.display==='none'||!image.complete){canvas.style.display='none';return}
  const frame=image.getBoundingClientRect(),parent=$('viewer').getBoundingClientRect();
  canvas.style.left=(frame.left-parent.left)+'px';canvas.style.top=(frame.top-parent.top)+'px';
  canvas.style.width=frame.width+'px';canvas.style.height=frame.height+'px';canvas.style.display='block';
  const ctx=canvas.getContext('2d');ctx.clearRect(0,0,640,480);
  for(const p of planData.points){
    ctx.beginPath();ctx.arc(p.u,p.v,p.index===planData.suggested?10:5,0,Math.PI*2);
    ctx.fillStyle=p.sampled?'#35e19a':p.reachable?'#ffbd5a':'#6b7888';ctx.fill();
    if(p.index===planData.suggested){ctx.strokeStyle='#60b8ff';ctx.lineWidth=3;ctx.stroke()}
  }
  if(selected){ctx.beginPath();ctx.arc(selected.u,selected.v,13,0,Math.PI*2);ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.stroke()}
}
async function loadPlan(){
  planData=await post('/api/calibration',{operation:'fine_plan',height_mm:number('height','顶面高度')});
  $('coverage').textContent=planData.sampled+'/'+planData.reachable+' 可达格';
  const next=planData.suggested?planData.points[planData.suggested-1]:null;
  $('nextPoint').textContent=next?`第${next.index}格 U${next.u} V${next.v}`:'已无待采可达格';
  drawGrid();
}
function renderSamples(){
  const rows=state?.calibration?.height_grasp?.fine_grasp_samples||[];
  $('sampleCount').textContent=rows.length;
  $('samples').textContent=rows.length?rows.map((r,i)=>`${String(i+1).padStart(2,'0')}  U${r.u} V${r.v}  高${r.height_mm}  X修正${(r.actual_x_mm-r.predicted_x_mm).toFixed(1)}  Y修正${(r.actual_y_mm-r.predicted_y_mm).toFixed(1)} mm`).join('\n'):'尚无实测试夹点。';
}
async function refresh(){
  try{
    const response=await fetch('/api/state',{cache:'no-store'});state=await response.json();
    $('badge').textContent=state.busy?'动作进行中':state.uncertain?'姿态待确认':'网页已连接';
    $('cameraState').textContent=state.camera;$('version').textContent=state.version||'未查询固件';
    $('job').textContent=state.busy?'执行 '+state.job:'空闲';$('error').textContent=state.error||'';
    $('pushPose').textContent=state.push_mm===null?'?':Number(state.push_mm).toFixed(1);
    $('yawPose').textContent=state.yaw_deg===null?'?':Number(state.yaw_deg).toFixed(1);
    $('liftPose').textContent=state.lift_mm??'?';$('clawPose').textContent=state.claw;
    $('precision').textContent=state.version==='RAW GRAB V7'?'V7：推出 0.1 mm / 旋转 0.1°':'小数动作需要 V7 固件；旧固件只接受整数';
    const verified=Boolean(trialId&&state.fine_trial?.id===trialId&&state.fine_trial.verify_lift_done&&!state.busy);
    $('confirmed').disabled=!verified;if(!verified)$('confirmed').checked=false;
    $('verifyStatus').textContent=verified?`已上提20mm，升降 ${state.fine_trial.verify_lift_mm} mm；请看实物`:'未完成悬空验证';
    document.querySelectorAll('.right button').forEach(button=>button.disabled=state.busy||state.uncertain&&button.id!=='query');
    $('record').disabled=state.busy||!verified;
    renderSamples();
    if(state.camera==='实时预览'&&!streaming){$('video').src='/stream?t='+Date.now();streaming=true;if(!frozenId){$('video').style.display='block';$('placeholder').style.display='none'}}
    else if(state.camera!=='实时预览'&&streaming){$('video').removeAttribute('src');streaming=false;$('video').style.display='none';if(!frozenId)$('placeholder').style.display='block'}
  }catch(error){$('badge').textContent='连接中断';$('error').textContent=error.message}
}
$('startCamera').onclick=()=>attempt(async()=>{await post('/api/vision-mode',{mode:'material'});await post('/api/camera',{start:true})});
$('stopCamera').onclick=()=>attempt(async()=>{await post('/api/camera',{start:false});showLive()});
$('freezeFrame').onclick=()=>attempt(async()=>{const r=await post('/api/calibration',{operation:'freeze'});frozenId=r.frame_id;clearSelection();$('video').style.display='none';$('placeholder').style.display='none';$('frozen').src='/snapshot.jpg?t='+Date.now();$('frozen').style.display='block'});
$('frozen').onload=drawGrid;$('liveFrame').onclick=()=>attempt(async()=>{await post('/api/calibration',{operation:'fine_clear'});showLive()});
$('frozen').onclick=event=>{if(!frozenId)return;const r=event.target.getBoundingClientRect();selected={u:Math.max(0,Math.min(639,Math.round((event.clientX-r.left)*640/r.width))),v:Math.max(0,Math.min(479,Math.round((event.clientY-r.top)*480/r.height)))};trialId=null;$('confirmed').checked=false;$('confirmed').disabled=true;$('selected').textContent=`U ${selected.u} · V ${selected.v}`;drawGrid()};
$('height').onchange=()=>{planData=null;clearSelection();$('coverage').textContent='高度已变，请刷新规划';$('grid').style.display='none'};
$('plan').onclick=()=>attempt(loadPlan);
$('predict').onclick=()=>attempt(async()=>{
  if(!frozenId||!selected)throw Error('先冻结画面并点击物块顶面圆心');
  const r=await post('/api/calibration',{operation:'fine_predict',frame_id:frozenId,...selected,height_mm:number('height','顶面高度')});
  trialId=r.id;$('confirmed').checked=false;$('confirmed').disabled=true;
  $('pushTarget').value=r.push_mm.toFixed(1);$('yawTarget').value=r.yaw_deg.toFixed(1);
  $('prediction').textContent=`车身 X ${r.x_mm.toFixed(2)} / Y ${r.y_mm.toFixed(2)} mm；推出 ${r.push_mm.toFixed(1)} mm，旋转 ${r.yaw_deg.toFixed(1)}°，下降 ${r.lift_mm} mm。当前局部修正 X ${r.correction_x_mm.toFixed(1)} / Y ${r.correction_y_mm.toFixed(1)} mm。`;
});
$('query').onclick=()=>attempt(()=>action('query'));
$('prepare').onclick=()=>attempt(()=>action('prepare'));
$('move').onclick=()=>attempt(async()=>{if(!trialId)throw Error('先选点解算');$('confirmed').checked=false;await action('fine_move',trialId)});
$('grasp').onclick=()=>attempt(async()=>{if(!trialId)throw Error('先选点解算');$('confirmed').checked=false;await action('fine_grasp',trialId)});
$('verify').onclick=()=>attempt(async()=>{if(!trialId)throw Error('先选点解算');$('confirmed').checked=false;await action('fine_verify',trialId)});
$('record').onclick=()=>attempt(async()=>{if(!trialId)throw Error('先选点解算');const r=await post('/api/calibration',{operation:'fine_record',trial_id:trialId,confirmed:$('confirmed').checked});trialId=null;$('confirmed').checked=false;$('prediction').textContent=`已保存第 ${r.sample_count} 点；该点修正 ${r.residual_mm.toFixed(1)} mm。请重新冻结并选下一个实物圆心。`;if(planData)await loadPlan()});
$('removeLast').onclick=()=>attempt(async()=>{if(!confirm('撤销最后一个实测试夹点？'))return;await post('/api/calibration',{operation:'fine_remove_last'});trialId=null;if(planData)await loadPlan()});
$('pushBack').onclick=()=>attempt(()=>action('push_step',-number('pushStep','推出步长')));
$('pushForward').onclick=()=>attempt(()=>action('push_step',number('pushStep','推出步长')));
$('pushTo').onclick=()=>attempt(()=>action('push_to',number('pushTarget','推出目标')));
$('yawLeft').onclick=()=>attempt(()=>action('yaw_to',oneDecimal(state.yaw_deg-number('yawStep','旋转步长'))));
$('yawRight').onclick=()=>attempt(()=>action('yaw_to',oneDecimal(state.yaw_deg+number('yawStep','旋转步长'))));
$('yawTo').onclick=()=>attempt(()=>action('yaw_to',number('yawTarget','旋转目标')));
$('open').onclick=()=>attempt(()=>action('open'));
$('close').onclick=()=>attempt(()=>action('close'));
$('cancel').onclick=()=>attempt(()=>post('/api/cancel',{}));
window.addEventListener('resize',drawGrid);
refresh();setInterval(refresh,900);
