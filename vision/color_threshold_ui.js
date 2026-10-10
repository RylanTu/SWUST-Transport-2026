
const $=id=>document.getElementById(id);
const colorNames={'1':'红','2':'黄','3':'蓝','4':'绿','5':'黑','6':'浅蓝／青'};
let streaming=false,frozenId=null,groupInitialized=false;
let thresholdPreviewUrl=null,thresholdPreviewRequest=0,thresholdGeneration=0;
let thresholdSampleCount=0;
function showSampleCount(n){thresholdSampleCount=n;$('thresholdSampleCount').textContent=`该颜色已采样 ${n} / 24 个位置`;}
let thresholdRoi=null,thresholdRoiMode=false,thresholdRoiStart=null;
function message(text){$('toast').textContent=text;$('toast').style.display='block';clearTimeout(message.timer);message.timer=setTimeout(()=>$('toast').style.display='none',4500)}
async function post(path,data){const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json','X-Calibration-Token':TOKEN},body:JSON.stringify(data)});const body=await r.json();if(!r.ok)throw Error(body.error||'请求失败');return body}
async function attempt(fn){try{await fn();await refresh()}catch(e){message(e.message)}}
function resetThresholdRoi(){thresholdRoi=null;thresholdRoiStart=null;thresholdRoiMode=false;$('selectThresholdRoi').textContent='框选颜色区域';$('thresholdRoiStatus').textContent='先冻结，再框选至少 10×10 像素纯色区域'}
function enableThresholdRoi(){thresholdRoiMode=true;$('selectThresholdRoi').textContent='退出框选';$('thresholdRoiStatus').textContent='在左侧冻结画面直接拖动，框选至少10×10像素的纯色区域'}
function clearPreview(){thresholdPreviewRequest++;$('thresholdPreview').removeAttribute('src');$('thresholdPreview').style.display='none';if(thresholdPreviewUrl)URL.revokeObjectURL(thresholdPreviewUrl);thresholdPreviewUrl=null}
function showLive(){thresholdGeneration++;resetThresholdRoi();frozenId=null;clearPreview();$('frozen').style.display='none';$('video').style.display=streaming?'block':'none';$('placeholder').style.display=streaming?'none':'block';$('saveFailedFrame').disabled=true;drawGrid()}
function imageFrame(image){const b=image.getBoundingClientRect(),scale=Math.min(b.width/640,b.height/480);return {left:b.left+(b.width-640*scale)/2,top:b.top+(b.height-480*scale)/2,width:640*scale,height:480*scale}}
function drawGrid(){const canvas=$('grid'),image=$('frozen');if(!frozenId||!image.naturalWidth){canvas.style.display='none';return}const r=imageFrame(image),p=$('viewer').getBoundingClientRect();canvas.style.left=(r.left-p.left-$('viewer').clientLeft)+'px';canvas.style.top=(r.top-p.top-$('viewer').clientTop)+'px';canvas.style.width=r.width+'px';canvas.style.height=r.height+'px';canvas.style.display='block';const c=canvas.getContext('2d');c.clearRect(0,0,640,480);if(thresholdRoi){c.strokeStyle='#ffd17f';c.lineWidth=2;c.strokeRect(thresholdRoi.x,thresholdRoi.y,thresholdRoi.width,thresholdRoi.height)}}
async function refresh(){try{const r=await fetch('/api/state');if(!r.ok)throw Error('读取状态失败');const s=await r.json();$('badge').textContent='已连接';$('cameraState').textContent=s.camera;if(!groupInitialized){groupInitialized=true;$('thresholdGroup').value=s.vision_mode||'material';await loadThreshold();}$('error').textContent=s.error||'';if(s.camera==='实时预览'&&!streaming){$('video').src='/stream?t='+Date.now();streaming=true;if(!frozenId)showLive()}else if(s.camera!=='实时预览'&&streaming){$('video').removeAttribute('src');streaming=false;if(!frozenId)showLive()}}catch(e){$('badge').textContent='连接中断';$('error').textContent=e.message}}
$('startCamera').onclick=()=>attempt(async()=>{await post('/api/vision-mode',{mode:$('thresholdGroup').value});showLive();await post('/api/camera',{start:true})});
$('stopCamera').onclick=()=>attempt(async()=>{await post('/api/camera',{start:false});showLive()});
$('freezeFrame').onclick=()=>attempt(async()=>{const r=await post('/api/calibration',{operation:'freeze'});thresholdGeneration++;resetThresholdRoi();clearPreview();frozenId=r.frame_id;enableThresholdRoi();$('video').style.display='none';$('placeholder').style.display='none';$('frozen').src='/snapshot.jpg?t='+Date.now();$('frozen').style.display='block';$('saveFailedFrame').disabled=false;$('captureDownload').style.display='none';await refreshThresholdPreview()});
$('liveFrame').onclick=()=>showLive();
$('frozen').onload=drawGrid;
$('saveFailedFrame').onclick=()=>attempt(async()=>{if(!frozenId)throw Error('先冻结画面');const r=await post('/api/failure-capture',{frame_id:frozenId,label:$('captureLabel').value,color:$('thresholdColor').value});$('captureDownload').href=r.url;$('captureDownload').textContent='下载 '+r.filename;$('captureDownload').style.display='inline';message('照片已保存')});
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
async function loadThreshold(){const generation=++thresholdGeneration;const data=await post('/api/color-threshold',{operation:'get',group:$('thresholdGroup').value,color:$('thresholdColor').value});if(generation!==thresholdGeneration)return;showSampleCount(data.sample_count||0);renderThresholdBands(data.bands);refreshThresholdPreview()}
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
$('selectThresholdRoi').onclick=()=>{if(!frozenId){message('先冻结一帧画面');return}thresholdRoiMode=!thresholdRoiMode;$('selectThresholdRoi').textContent=thresholdRoiMode?'退出框选':'框选颜色区域';$('thresholdRoiStatus').textContent=thresholdRoiMode?'在左侧冻结画面拖出纯色区域；框选用于颜色采样':'已退出框选';};
$('frozen').style.touchAction='none';
$('frozen').draggable=false;
$('frozen').ondragstart=event=>event.preventDefault();
$('frozen').onpointerdown=event=>{if(!thresholdRoiMode||!frozenId||event.button!==0)return;const r=imageFrame($('frozen'));if(event.clientX<r.left||event.clientX>r.left+r.width||event.clientY<r.top||event.clientY>r.top+r.height)return;thresholdGeneration++;thresholdRoiStart=thresholdPoint(event);$('frozen').setPointerCapture(event.pointerId);event.preventDefault()};
function updateThresholdRoi(event){if(!thresholdRoiStart)return;const p=thresholdPoint(event);thresholdRoi={x:Math.min(p.x,thresholdRoiStart.x),y:Math.min(p.y,thresholdRoiStart.y),width:Math.abs(p.x-thresholdRoiStart.x),height:Math.abs(p.y-thresholdRoiStart.y)};drawGrid()}
$('frozen').onpointermove=updateThresholdRoi;
$('frozen').onpointerup=event=>{if(!thresholdRoiStart)return;updateThresholdRoi(event);thresholdRoiStart=null;$('thresholdRoiStatus').textContent=`采样框 ${thresholdRoi.width}×${thresholdRoi.height} 像素；点击添加当前位置采样，再换位置或汇总`;};
$('frozen').onpointercancel=()=>{thresholdRoiStart=null};
function thresholdSampleRequest(operation){
  if(!frozenId||!thresholdRoi||thresholdRoi.width<10||thresholdRoi.height<10)throw Error('先冻结并框选至少 10×10 像素的纯色区域');
  return {operation,group:$('thresholdGroup').value,color:$('thresholdColor').value,frame_id:frozenId,roi:{...thresholdRoi}};
}
$('addThresholdSample').onclick=()=>attempt(async()=>{
  const request=thresholdSampleRequest('sample'),generation=++thresholdGeneration;
  $('addThresholdSample').disabled=true;
  try{const r=await post('/api/color-threshold',request);if(generation!==thresholdGeneration)return;showSampleCount(r.sample_count);resetThresholdRoi();drawGrid();message(`已加入第 ${r.sample_count} 个位置，可换位置重新冻结继续采样`)}finally{$('addThresholdSample').disabled=false}
});
$('clearThresholdSamples').onclick=()=>attempt(async()=>{
  const generation=++thresholdGeneration,r=await post('/api/color-threshold',{operation:'clear_samples',group:$('thresholdGroup').value,color:$('thresholdColor').value});
  if(generation!==thresholdGeneration)return;showSampleCount(r.sample_count);message('该颜色采样已清空，已保存阈值未改变');
});
$('autoThreshold').onclick=()=>attempt(async()=>{
  const request=thresholdSampleCount ? {operation:'auto',group:$('thresholdGroup').value,color:$('thresholdColor').value,use_samples:true} : thresholdSampleRequest('auto');
  const generation=++thresholdGeneration;$('autoThreshold').disabled=true;
  try{const r=await post('/api/color-threshold',request);if(generation!==thresholdGeneration)return;renderThresholdBands(r.bands);await refreshThresholdPreview(true);$('thresholdRoiStatus').textContent=`已汇总 ${r.sample_count} 个位置：最低有效像素 ${r.coverage}%，质量 ${r.quality}；尚未保存`;message('已生成建议阈值；在各个位置检查掩膜后再保存')}finally{$('autoThreshold').disabled=false}
});
$('thresholdGroup').onchange=()=>attempt(async()=>{thresholdGeneration++;thresholdPreviewRequest++;resetThresholdRoi();await post('/api/vision-mode',{mode:$('thresholdGroup').value});showLive();await loadThreshold();message('用途已切换，请重新冻结画面')});
$('loadThreshold').onclick=()=>attempt(loadThreshold);
$('thresholdColor').onchange=()=>{thresholdPreviewRequest++;resetThresholdRoi();if(frozenId)enableThresholdRoi();drawGrid();attempt(loadThreshold)};
$('saveThreshold').onclick=()=>attempt(async()=>{const bands=thresholdValues(),group=$('thresholdGroup').value,color=$('thresholdColor').value,generation=++thresholdGeneration;$('saveThreshold').disabled=true;try{const r=await post('/api/color-threshold',{operation:'save',group,color,bands});if(generation===thresholdGeneration){renderThresholdBands(r.bands);refreshThresholdPreview()}message(`${group==='ring'?'圆环':'物块'}${colorNames[r.color]}色 HSV 阈值已保存并立即应用`)}finally{$('saveThreshold').disabled=false}});

window.addEventListener('resize',drawGrid);new ResizeObserver(drawGrid).observe($('viewer'));
refresh();loadThreshold().catch(e=>message(e.message));setInterval(refresh,1000);

window.addEventListener('pagehide',()=>{if(thresholdPreviewUrl)URL.revokeObjectURL(thresholdPreviewUrl);$('video').removeAttribute('src')});
