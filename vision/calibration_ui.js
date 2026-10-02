// Shared TOKEN, post(), perform(), state and el() come from the main page.
let frozenId=null,calibrationClick=null,targetPrediction=null;
let fineTrialId=null;
let fineTrialRestored=false;
let finePlanData=null;
const fineColorNames={'1':'红','2':'黄','3':'蓝','4':'绿','5':'黑','6':'青'};
let predictionGeometry=null;
let pointSelectionInitialized=false;
let planeCoverage=null;
const MAX_PLANE_POINTS=180;
const calNumber=id=>{const s=el(id).value.trim();if(!s||!Number.isFinite(Number(s)))throw Error('请填写有效数值');return Number(s)};
const calibration=(operation,data={})=>post('/api/calibration',{operation,...data});
const heightTemplate={corners_xy_mm:[[null,null],[null,null],[null,null],[null,null]],corners_uv:[[2,0],[637,0],[637,479],[2,479]],camera_x_mm:0,camera_y_mm:200,camera_height_mm:330,target_height_mm:145,grasp_lift_mm:45,pivot_x_mm:null,pivot_y_mm:null,reach_offset_mm:null,reach_per_push:null,yaw_center_deg:null,yaw_sign:null,lift_zero_height_mm:null,lift_per_mm:null,push_min_mm:1,push_max_mm:190,yaw_min_deg:0,yaw_max_deg:360};
const heightScalarFields={camera_x_mm:'heightCameraX',camera_y_mm:'heightCameraY',camera_height_mm:'heightCameraH',target_height_mm:'heightTargetH',pivot_x_mm:'heightPivotX',pivot_y_mm:'heightPivotY',reach_offset_mm:'heightReachOffset',reach_per_push:'heightReachPerPush',yaw_center_deg:'heightYawCenter',lift_zero_height_mm:'heightLiftZero',lift_per_mm:'heightLiftPerMm',push_min_mm:'heightPushMin',push_max_mm:'heightPushMax',yaw_min_deg:'heightYawMin',yaw_max_deg:'heightYawMax'};
const heightCornerFields=[['heightTlX','heightTlY'],['heightTrX','heightTrY'],['heightBrX','heightBrY'],['heightBlX','heightBlY']];
const heightPixelFields=[['heightTlU','heightTlV'],['heightTrU','heightTrV'],['heightBrU','heightBrV'],['heightBlU','heightBlV']];
const heightValue=(id,label)=>{const s=el(id).value.trim();if(!s||!Number.isFinite(Number(s)))throw Error('请填写“'+label+'”');return Number(s)};
let heightAutoConfig={};
function heightToForm(config){
  const c={...heightTemplate,...config};
  heightAutoConfig={...config};
  heightCornerFields.forEach((ids,i)=>ids.forEach((id,j)=>el(id).value=c.corners_xy_mm[i][j]??''));
  heightPixelFields.forEach((ids,i)=>ids.forEach((id,j)=>el(id).value=c.corners_uv[i][j]));
  for(const [key,id] of Object.entries(heightScalarFields))el(id).value=c[key]??'';
  el('heightGraspLift').value=c.grasp_lift_mm??'';
  el('heightYawSign').value=String(c.yaw_sign??1);
  el('heightConfig').value=JSON.stringify(c,null,2);
}
function heightFromForm(){
  const labels=['左上','右上','右下','左下'];
  const c={...heightTemplate,...heightAutoConfig};
  delete c.fine_grasp_samples; // 实测试夹点由服务端保存，表单不回传旧副本。
  c.corners_xy_mm=heightCornerFields.map((ids,i)=>ids.map((id,j)=>heightValue(id,labels[i]+' '+(j?'Y':'X'))));
  c.corners_uv=heightPixelFields.map((ids,i)=>ids.map((id,j)=>heightValue(id,labels[i]+'像素 '+(j?'V':'U'))));
  const fixedLift=el('heightGraspLift').value.trim();
  for(const [key,id] of Object.entries(heightScalarFields)){
    if(fixedLift&&(key==='lift_zero_height_mm'||key==='lift_per_mm')&&!el(id).value.trim()){delete c[key];continue}
    c[key]=heightValue(id,el(id).parentElement.childNodes[0].textContent.trim());
  }
  if(fixedLift)c.grasp_lift_mm=heightValue('heightGraspLift','原料区固定下降软件量');
  else delete c.grasp_lift_mm;
  c.yaw_sign=Number(el('heightYawSign').value);
  el('heightConfig').value=JSON.stringify(c,null,2);
  return c;
}
heightToForm(heightTemplate);
let heightLoaded=false;
el('captureFiducial').onclick=()=>perform(async()=>{const r=await calibration('fiducial_sample');calibrationText('fiducialLensResult',`已采集 ${r.samples} 张；本张识别 ${r.tags} 个标签（ID ${r.ids.join(', ')}）`) });
el('fitFiducialLens').onclick=()=>perform(async()=>{const r=await calibration('fit_fiducial_lens');calibrationText('fiducialLensResult',`镜头标定完成：${r.sample_count} 张，RMS ${r.rms_px.toFixed(3)} px`) });
el('fitFiducialGround').onclick=()=>perform(async()=>{const r=await calibration('fiducial_ground',{origin_x_mm:calNumber('fiducialOriginX'),origin_y_mm:calNumber('fiducialOriginY'),tag_mm:calNumber('fiducialTagMm')});const draft={...heightTemplate,...heightAutoConfig};for(const [key,id] of Object.entries(heightScalarFields)){if(el(id).value.trim())draft[key]=Number(el(id).value)}draft.yaw_sign=Number(el('heightYawSign').value);heightToForm({...draft,...r});calibrationText('fiducialGroundResult',`识别ID ${r.detected_ids.join(', ')}；标签实测边长 ${r.fiducial_tag_mm.toFixed(2)} mm；相机光心高度 ${r.camera_height_mm.toFixed(1)} mm；地面最大误差 ${r.metrics.ground_max_mm.toFixed(2)} mm。`) });
el('usePlaneForGrasp').onclick=()=>perform(async()=>{const c=await calibration('use_plane_for_height_grasp');heightToForm(c);calibrationText('heightResult','已采用经过独立验证的地面映射。请在采样覆盖范围内冻结画面、点击目标计算。')});
el('configureRawGrasp').onclick=()=>perform(async()=>{const c=await calibration('configure_raw_grasp',{camera_x_mm:calNumber('heightCameraX'),camera_y_mm:calNumber('heightCameraY'),camera_height_mm:calNumber('heightCameraH'),target_height_mm:calNumber('heightTargetH'),grasp_lift_mm:calNumber('heightGraspLift')});heightToForm(c);calibrationText('heightResult','已保存当前地面映射和圆周模型的原料区夹取配置；请先核对多个目标，再导出编译烧录。')});
el('useCurrentArmPush').onclick=()=>{if(!state||state.push_mm===null||state.yaw_deg===null)return toast('先查询主控并执行机械臂准备位');el('armTargetPush').value=state.push_mm;el('armTargetYaw').value=state.yaw_deg};
el('captureArmTarget').onclick=()=>perform(async()=>{if(!frozenId||!calibrationClick)throw Error('先冻结画面并点击地面靶心');if(!state||!state.pose_ready)throw Error('先查询主控姿态；机械标定只采用主控回报值');const r=await calibration('arm_xy_sample',{...calibrationClick,frame_id:frozenId,push_mm:state.push_mm,yaw_deg:state.yaw_deg});calibrationText('armTargetResult',`已按主控姿态记录：推出 ${state.push_mm} mm、机械臂PWM角度 ${state.yaw_deg}°；靶点 X=${r.x_mm.toFixed(1)} Y=${r.y_mm.toFixed(1)} mm。`) });
el('fitArmTargets').onclick=()=>perform(async()=>{const r=await calibration('fit_arm_xy');const draft={...heightTemplate,...heightAutoConfig};for(const [key,id] of Object.entries(heightScalarFields)){if(el(id).value.trim())draft[key]=Number(el(id).value)}heightToForm({...draft,...r});calibrationText('armTargetResult',`圆周参数已拟合：XY最大残差 ${r.metrics.max_xy_mm.toFixed(2)} mm；样本最多在标定边界外 ${(r.metrics.max_sample_extrapolation_px??0).toFixed(1)} px；结果已填入。`) });
el('useCurrentLift').onclick=()=>{if(!state||state.lift_mm===null)return toast('网页当前升降坐标未知，请先查询并采用坐标');el('liftSampleSoftware').value=state.lift_mm};
el('captureLiftSample').onclick=()=>perform(async()=>{const r=await calibration('lift_sample',{lift_mm:calNumber('liftSampleSoftware'),contact_height_mm:calNumber('liftSampleHeight')});calibrationText('liftSampleResult',`已记录：升降 ${r.lift_mm.toFixed(1)} mm，对应接触高度 ${r.contact_height_mm.toFixed(1)} mm。`) });
el('fitLiftSamples').onclick=()=>perform(async()=>{const r=await calibration('fit_lift');const draft={...heightTemplate,...heightAutoConfig};for(const [key,id] of Object.entries(heightScalarFields)){if(el(id).value.trim())draft[key]=Number(el(id).value)}heightToForm({...draft,...r});calibrationText('liftSampleResult',`升降参数已拟合：零位高度 ${r.lift_zero_height_mm.toFixed(2)} mm，每下降1mm软件量 ${r.lift_per_mm.toFixed(4)}；结果已填入。`) });
el('clearArmSamples').onclick=()=>perform(async()=>{if(!window.confirm('清空全部平面与升降机械样本？'))return;await calibration('clear_arm_samples');calibrationText('armTargetResult','机械平面样本已清空。');calibrationText('liftSampleResult','升降样本已清空。')});
el('saveHeightConfig').onclick=()=>perform(async()=>{await calibration('height_grasp',{config:heightFromForm()});calibrationText('heightResult','已保存。先用冻结画面验证多个位置，再导出配置编译烧录。')});
el('loadHeightJson').onclick=()=>perform(async()=>{const config=JSON.parse(el('heightConfig').value);heightToForm(config);toast('JSON 已载入表单，检查后点击“保存标定”。')});
el('heightPredict').onclick=()=>el('circularPredict').click();
function drawFineGrid(){
  const canvas=el('fineGridOverlay'),image=el('calibrationImage');
  if((!finePlanData&&!planeCoverage)||!frozenId||image.style.display==='none'){canvas.style.display='none';return}
  canvas.style.display='block';
  const ctx=canvas.getContext('2d');ctx.clearRect(0,0,640,480);
  if(planeCoverage){
    const hull=planeCoverage.sampled_pixel_hull||[];
    if(hull.length){ctx.beginPath();ctx.moveTo(hull[0][0],hull[0][1]);for(const p of hull.slice(1))ctx.lineTo(p[0],p[1]);ctx.closePath();ctx.strokeStyle='#22c55e';ctx.lineWidth=2;ctx.stroke()}
    for(const p of planeCoverage.metrics.frame_targets||[]){
      ctx.beginPath();ctx.arc(p.u,p.v,8,0,2*Math.PI);ctx.strokeStyle=p.inside_sampled_hull&&p.nearest_check_px<=140?'#22c55e':'#ef4444';ctx.lineWidth=3;ctx.stroke();
    }
  }
  if(finePlanData){for(const point of finePlanData.points){
    ctx.beginPath();ctx.arc(point.u,point.v,point.index===finePlanData.suggested?10:5,0,2*Math.PI);
    ctx.fillStyle=point.sampled?'#22c55e':point.reachable?'#f59e0b':'#718096';ctx.fill();
    if(point.index===finePlanData.suggested){ctx.strokeStyle='#49a8ff';ctx.lineWidth=3;ctx.stroke()}
  }
  }
}
async function loadFinePlan(){
  finePlanData=await calibration('fine_plan',{height_mm:calNumber('fineHeight')});
  const p=finePlanData;
  calibrationText('finePlanResult',`40 点中 ${p.reachable} 点位于地面标定覆盖且机械可达范围，已实测 ${p.sampled} 点；累计 ${p.sample_count} 条历史成功试夹记录。${p.suggested?`建议下一点：${p.suggested}，约 U=${p.points[p.suggested-1].u} V=${p.points[p.suggested-1].v}。请将物块放到附近后点击其真实圆心。`:'没有待采可达点。'}灰点不可用于自动试夹；要覆盖它们，需先扩大地面标定或机械可达范围。`);
  drawFineGrid();
}
el('finePlan').onclick=()=>perform(loadFinePlan);
el('fineHeight').onchange=()=>{finePlanData=null;fineTrialId=null;el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;drawFineGrid()};
el('finePredict').onclick=()=>perform(async()=>{
  if(!frozenId||!calibrationClick)throw Error('先冻结原料区画面并点击物块顶面圆心');
  if(!state||state.vision_mode!=='material')throw Error('请切到原料物块模式');
  const r=await calibration('fine_predict',{...calibrationClick,frame_id:frozenId,height_mm:calNumber('fineHeight')});
  fineTrialId=r.id;el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;
  calibrationText('fineResult',`识别颜色：${r.color?(fineColorNames[r.color]||'未知')+'色':'未识别（使用手动点位）'}。目标 U=${r.u} V=${r.v}，顶面 ${r.height_mm} mm；解算推出 ${r.push_mm} mm、机械臂旋转 ${r.yaw_deg}°、下降 ${r.lift_mm} mm。当前精细修正 X=${r.correction_x_mm.toFixed(1)} Y=${r.correction_y_mm.toFixed(1)} mm。可手动微调推出和旋转；试夹后上移20mm并确认，保存的是主控实际姿态。`);
});
el('fineMove').onclick=()=>perform(async()=>{if(!fineTrialId)throw Error('先选点解算试夹');el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;await post('/api/action',{action:'fine_move',value:fineTrialId})});
el('fineGrasp').onclick=()=>perform(async()=>{if(!fineTrialId)throw Error('先选点解算试夹');el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;await post('/api/action',{action:'fine_grasp',value:fineTrialId})});
el('fineVerify').onclick=()=>perform(async()=>{if(!fineTrialId)throw Error('先选点解算试夹');el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;await post('/api/action',{action:'fine_verify',value:fineTrialId});calibrationText('fineVerifyState','正在上移20mm；请等主控回报后观察物块是否仍被夹住。')});
el('fineRecord').onclick=()=>perform(async()=>{
  if(!fineTrialId)throw Error('先选点解算试夹');
  if(!state?.fine_trial?.verify_lift_done)throw Error('先一键上移20mm并确认物块仍被夹住');
  const r=await calibration('fine_record',{trial_id:fineTrialId,confirmed:el('fineConfirmed').checked});
  fineTrialId=null;el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;
  calibrationText('fineResult',`已记录第 ${r.sample_count} 个实测点：主控实际推出 ${Number(r.sample.push_mm).toFixed(1)} mm、旋转 ${Number(r.sample.yaw_deg).toFixed(1)}°、夹取下降 ${r.sample.lift_mm} mm；XY 修正 ${r.residual_mm.toFixed(1)} mm。`);
  if(finePlanData)await loadFinePlan();
});
el('fineRemoveLast').onclick=()=>perform(async()=>{
  if(!window.confirm('撤销最后一个精细试夹点？'))return;
  await calibration('fine_remove_last');fineTrialId=null;el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;
  calibrationText('fineResult','已撤销最后一个实测点，请重新选点解算。');
  if(finePlanData)await loadFinePlan();
});
el('circularPredict').onclick=()=>perform(async()=>{
  if(!frozenId||!calibrationClick)throw Error('先冻结画面并点击目标');
  const z=el('heightTargetH').value.trim()?calNumber('heightTargetH'):0;
  const params={...calibrationClick,frame_id:frozenId,target_height_mm:z};
  if(z>0){params.camera_x_mm=calNumber('heightCameraX');params.camera_y_mm=calNumber('heightCameraY');params.camera_height_mm=calNumber('heightCameraH')}
  if(el('heightGraspLift').value.trim())params.grasp_lift_mm=calNumber('heightGraspLift');
  else if(el('heightLiftZero').value.trim()&&el('heightLiftPerMm').value.trim()){
    params.lift_zero_height_mm=calNumber('heightLiftZero');params.lift_per_mm=calNumber('heightLiftPerMm')
  }
  const r=await calibration('circular_predict',params);
  const region=r.inside_sampled_hull?'位于已采样画面范围':`在已采样范围外 ${r.extrapolation_distance_px.toFixed(1)} px，属于未经验证的外推`;
  const rangeName=r.measured_push_range_known?'机械实测推出区间':'配置推出区间';
  const message=`车身 X=${r.x_mm.toFixed(1)}, Y=${r.y_mm.toFixed(1)} mm；相对旋转轴 dx=${r.relative_x_mm.toFixed(1)}, dy=${r.relative_y_mm.toFixed(1)} mm；圆周半径=${r.radius_mm.toFixed(1)} mm；推出=${r.push_mm.toFixed(1)} mm；旋转=${r.yaw_deg.toFixed(1)}°${r.lift_mm===undefined?'':`；下降=${r.lift_mm.toFixed(1)} mm`}。${region}；${r.within_measured_push_range?'在':'超出'}${rangeName}。仅供预览，未移动。`;
  calibrationText('circularResult',message);
  calibrationText('heightResult',message);
});
function calibrationText(id,text){el(id).textContent=text}
async function refreshCalibration(){
  if(!state)return;
  const c=state.calibration;if(!c)return;
  if(!fineTrialRestored){fineTrialRestored=true;if(state.fine_trial?.id)fineTrialId=state.fine_trial.id}
  if(!heightLoaded&&c.height_grasp){heightToForm(c.height_grasp);heightLoaded=true}
  if(c.height_grasp){const rows=c.height_grasp.fine_grasp_samples||[];calibrationText('fineSamples',rows.length?rows.map((r,i)=>`${i+1}. U=${r.u} V=${r.v} 高=${r.height_mm}mm 实际推出=${r.push_mm??'旧样本'} 旋转=${r.yaw_deg??'旧样本'}° 下降=${r.lift_mm??'旧样本'}mm 修正 X=${(r.actual_x_mm-r.predicted_x_mm).toFixed(1)} Y=${(r.actual_y_mm-r.predicted_y_mm).toFixed(1)}mm`).join('\n'):'尚无实测点。')}
  const verified=Boolean(fineTrialId&&state.fine_trial?.id===fineTrialId&&state.fine_trial.verify_lift_done&&!state.busy);
  el('fineConfirmed').disabled=!verified;
  if(!verified)el('fineConfirmed').checked=false;
  calibrationText('fineVerifyState',verified?`主控已回报上移20mm，当前升降 ${state.fine_trial.verify_lift_mm}mm；请确认物块悬空仍被夹住后再勾选记录。`:'尚未完成上移验证；未验证的试夹不会保存。');
  if(c.fiducial_samples!==undefined&&!c.lens)calibrationText('fiducialLensResult',`已采集 ${c.fiducial_samples}/12 张标签板`);
  if(c.arm_xy_fit)calibrationText('armTargetResult',`已有 ${c.arm_xy_samples.length} 个对准点；XY最大残差 ${c.arm_xy_fit.metrics.max_xy_mm.toFixed(2)} mm${c.arm_xy_fit.mapping_source==='measured_plane'?`，使用当前地面坐标；旧样本越出边界最多 ${(c.arm_xy_fit.metrics.max_sample_extrapolation_px??0).toFixed(1)} px`:'，旧坐标系，需重新点“拟合平面参数”'}`);
  else if(c.arm_xy_samples&&c.arm_xy_samples.length)calibrationText('armTargetResult',`已记录 ${c.arm_xy_samples.length}/6 个夹爪对准点`);
  if(c.lift_fit)calibrationText('liftSampleResult',`已有 ${c.lift_samples.length} 个接触高度；最大误差 ${c.lift_fit.metrics.max_z_mm.toFixed(2)} mm`);
  else if(c.lift_samples&&c.lift_samples.length)calibrationText('liftSampleResult',`已记录 ${c.lift_samples.length}/2 个升降接触样本`);
  const modernArm=['RAW GRAB V6','RAW GRAB V7'].includes(state.version);
  calibrationText('rawAlignmentState',modernArm?'独立机械臂标定：无需跑图或解锁；'+(state.pose_ready?'准备位已建立':'点击“转到夹取准备位”建立坐标基准'):'原料对齐状态：'+(state.raw_alignment||'尚未查询或旧固件不支持'));
  el('legacyUnlockCheck').style.display=modernArm?'none':'';el('rawUnlock').style.display=modernArm?'none':'';el('adoptBox').style.display=modernArm?'none':'';
  el('pwmQuery').disabled=state.busy;
  calibrationText('pwmState',state.claw_pwm?'夹爪PWM：'+state.claw_pwm.join(' / ')+'；P=比较脉宽，E=使能，M=引脚模式，A=复用；S=分频，N=周期，TICK=计数器变化':'尚未读取；需要本次RAW GRAB V4固件。读取寄存器不能代替测量实际信号线。');
  const geometry=JSON.stringify([c.plane,c.mechanical,c.origin_x_mm,c.origin_y_mm,c.height_mm,c.reference_confirmed]);
  if(predictionGeometry!==null&&geometry!==predictionGeometry){targetPrediction=null;el('fillPrediction').disabled=true;calibrationText('targetResult','标定参数已变化，请重新计算目标。')}
  predictionGeometry=geometry;
  calibrationText('pointRows',c.points.map(p=>`${p.id}  U=${p.u} V=${p.v}  板坐标(${p.x_mm},${p.y_mm}) ${p.role==='train'?'拟合':'验证'}`).join('\n')||'尚未采样');
  if(!pointSelectionInitialized){
    const saved=new Set(c.points.map(p=>Number(p.id.slice(1))));
    let next=1;while(next<=MAX_PLANE_POINTS&&saved.has(next))next++;
    el('pointIndex').value=String(Math.min(next,MAX_PLANE_POINTS));
    pointSelectionInitialized=true;
    syncBoardOffset(c);
  }
  calibrationText('planeResult',c.plane?`平面验证：RMS ${c.plane.metrics.check.rms_mm.toFixed(2)} mm，最大 ${c.plane.metrics.check.max_mm.toFixed(2)} mm；实测点覆盖 ${(c.plane.metrics.coverage_percent??0).toFixed(1)}% 画面。${c.plane.full_frame_fit?'现有点已拟合整幅画面的坐标映射；实测区外为外推，误差未经独立验证。':'旧映射仅允许实测凸包内目标。'}`:'尚未建立合格的平面映射');
  planeCoverage=c.plane;
  drawFineGrid();
  if(c.plane){
    const h=c.plane.pixel_to_board_mm;
    const targets=c.plane.metrics.frame_targets||[];
    const complete=targets.filter(p=>p.inside_sampled_hull&&p.nearest_check_px<=140);
    const missing=targets.filter(p=>!p.inside_sampled_hull||p.nearest_check_px>140);
    calibrationText('coveragePlan',`现有数据已推算整幅画面。有效画面内圈四角中 ${complete.length}/4 有邻近的独立验证点；${missing.length?'其余 '+missing.map(p=>p.name).join('、')+' 属于外推。':'四角均有附近验证点。'}绿色线是实测边界，红圈标出外推区域。外推点可解算，但当前位置误差不能由现有采样直接证明。`);
    const corners=[['左上',2,0],['右上',637,0],['右下',637,479],['左下',2,479]];
    const mapped=corners.map(([name,u,v])=>{const w=h[2][0]*u+h[2][1]*v+h[2][2];if(Math.abs(w)<1e-9)return `${name}：映射奇点`;const x=(h[0][0]*u+h[0][1]*v+h[0][2])/w+c.origin_x_mm;const y=(h[1][0]*u+h[1][1]*v+h[1][2])/w+c.origin_y_mm;return `${name}(${u},${v})→车身(${x.toFixed(1)},${y.toFixed(1)}) mm`});
    calibrationText('fullFramePreview',`全画面地面坐标推算：${mapped.join('；')}。四角距实测范围约 ${(c.plane.metrics.frame_corner_extrapolation_px||[]).map(v=>v.toFixed(0)).join('、')} px（左上、右上、右下、左下）；这些坐标是现有点拟合的外推值。`);
  }else{calibrationText('fullFramePreview','拟合平面后显示全画面四角的推算坐标。');calibrationText('coveragePlan','拟合平面后显示实测覆盖与外推区域。')}
  calibrationText('mechanicalRows',c.mechanical_points.map(p=>`推出 ${p.push_mm} mm → 轮边距离 ${p.distance_mm} mm (${p.role==='train'?'拟合':'验证'})`).join('\n')||'尚未采样');
  calibrationText('mechanicalResult',c.mechanical?`轮边距离 = ${c.mechanical.scale.toFixed(4)} × 名义推出 + ${c.mechanical.offset_mm.toFixed(2)} mm；验证最大误差 ${c.mechanical.max_check_error_mm.toFixed(2)} mm`:'尚未建立合格的机械映射');
  calibrationText('lensResult',`本次样本 ${c.lens_samples}/25；${c.lens?`已保存内参，RMS ${c.lens.rms_px.toFixed(3)} px (${c.lens.sample_count}张)`:'尚未标定'}；网页去畸变${c.undistort?'开启':'关闭'}`);
  el('undistort').checked=c.undistort;
  document.querySelectorAll('.calibrationAction').forEach(b=>b.disabled=state.busy);
  if(frozenId&&window.lastCalMode!==undefined&&window.lastCalMode!==c.undistort){invalidateFreeze()}
  window.lastCalMode=c.undistort;
}
function invalidateFreeze(){frozenId=null;calibrationClick=null;targetPrediction=null;fineTrialId=null;el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;el('calibrationImage').removeAttribute('src');el('calibrationImage').style.display='none';el('fillPrediction').disabled=true;drawFineGrid()}
function syncBoardOffset(c){
  const index=Number(el('pointIndex').value);
  const first=Math.floor((index-1)/15)*15+1;
  const saved=c.points.find(p=>Number(p.id.slice(1))>=first&&Number(p.id.slice(1))<first+15);
  el('boardOffsetX').value=saved?.board_offset_x_mm??'';
  el('boardOffsetY').value=saved?.board_offset_y_mm??'';
  calibrationText('boardOffsetHint',saved?'已载入这次摆板保存的偏移。':'新的一次摆板：请先实测 P01 相对首次 P01 的 X/Y 偏移。');
}
for(let n=1;n<=MAX_PLANE_POINTS;n++) {const o=document.createElement('option');o.value=n;const local=(n-1)%15;o.textContent=`第${Math.floor((n-1)/15)+1}次 P${String(n).padStart(2,'0')}（板内 P${String(local+1).padStart(2,'0')}，${(local%5)*40},${Math.floor(local/5)*40}）${local<10?'拟合':'验证'}`;el('pointIndex').append(o)}
el('pointIndex').onchange=()=>{if(state?.calibration)syncBoardOffset(state.calibration)};
el('freezeFrame').onclick=()=>perform(async()=>{const r=await calibration('freeze');frozenId=r.frame_id;calibrationClick=null;targetPrediction=null;fineTrialId=null;el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;el('fillPrediction').disabled=true;el('calibrationImage').src='/snapshot.jpg?t='+Date.now();el('calibrationImage').style.display='block';drawFineGrid();calibrationText('calibrationSelected','点击冻结图上的黑点中心或目标圆心。')});
el('calibrationImage').onclick=e=>{const r=e.target.getBoundingClientRect();calibrationClick={u:Math.min(639,Math.max(0,Math.round((e.clientX-r.left)*640/r.width))),v:Math.min(479,Math.max(0,Math.round((e.clientY-r.top)*480/r.height)))};targetPrediction=null;fineTrialId=null;el('fineConfirmed').checked=false;el('fineConfirmed').disabled=true;el('fillPrediction').disabled=true;calibrationText('calibrationSelected',`选中 U=${calibrationClick.u}，V=${calibrationClick.v}`)};
el('recordPoint').onclick=()=>perform(async()=>{if(!frozenId||!calibrationClick)throw Error('先冻结画面并点击黑点');const index=Number(el('pointIndex').value);await calibration('point',{index,...calibrationClick,board_offset_x_mm:calNumber('boardOffsetX'),board_offset_y_mm:calNumber('boardOffsetY'),frame_id:frozenId});el('pointIndex').value=Math.min(MAX_PLANE_POINTS,index+1);if(index<MAX_PLANE_POINTS&&index%15===0){el('boardOffsetX').value='';el('boardOffsetY').value='';calibrationText('boardOffsetHint','新的一次摆板：请先实测 P01 相对首次 P01 的 X/Y 偏移。')}});
el('clearSelectedBoard').onclick=()=>perform(async()=>{const board=Math.floor((Number(el('pointIndex').value)-1)/15)+1;const first=(board-1)*15+1;if(!window.confirm(`清空第 ${board} 次摆板的 P${first}–P${first+14}？其余次数保留，平面须重新拟合。`))return;await calibration('clear_board',{board});pointSelectionInitialized=false;invalidateFreeze()});
for(const [id,op] of [['fitPlane','fit_plane'],['clearPlane','clear_points'],['fitMechanical','fit_mechanical'],['clearMechanical','clear_mechanical'],['captureLens','lens_sample'],['fitLens','fit_lens'],['clearLens','clear_lens']])el(id).onclick=()=>perform(async()=>{if(op.startsWith('clear_')&&!window.confirm('清空对应采样和结果？'))return;await calibration(op);if(op==='fit_lens'||op==='clear_lens')invalidateFreeze()});
el('saveReference').onclick=()=>perform(()=>calibration('reference',{origin_x_mm:calNumber('boardOriginX'),origin_y_mm:calNumber('boardOriginY'),height_mm:calNumber('planeHeight')}));
el('recordMechanical').onclick=()=>perform(()=>calibration('mechanical_point',{push_mm:calNumber('samplePush'),distance_mm:calNumber('sampleDistance'),role:el('mechanicalRole').value}));
el('useCurrentPush').onclick=()=>{if(state.push_mm===null)return toast('当前名义推出位置未知');el('samplePush').value=state.push_mm};
el('undistort').onchange=()=>perform(async()=>{if(!window.confirm('切换图像坐标会清空平面点和映射，需要重新采样。继续？'))return;await calibration('undistort',{enabled:el('undistort').checked});invalidateFreeze()});
el('rawUnlock').onclick=()=>{if(!el('rawManualConfirmed').checked)return toast('先现场确认并勾选手动标定说明');action('raw_unlock',1)};
el('predictTarget').onclick=()=>perform(async()=>{if(!frozenId||!calibrationClick)throw Error('先冻结并点击目标');targetPrediction=await calibration('predict',{...calibrationClick,frame_id:frozenId});const p=targetPrediction;calibrationText('targetResult',`板面 X=${p.board_x_mm.toFixed(2)} Y=${p.board_y_mm.toFixed(2)} mm；车身左右偏移=${p.lateral_mm.toFixed(2)} mm；轮边距离=${p.wheel_distance_mm.toFixed(2)} mm；名义推出=${p.push_mm===null?'需先标机械':p.push_mm.toFixed(2)+' mm'}。${p.within_mechanical_samples?'在机械实测范围内':'不在机械实测范围内，请补测'}`);el('fillPrediction').disabled=p.push_mm===null||!p.within_mechanical_samples||Math.abs(p.lateral_mm)>3});
el('fillPrediction').onclick=()=>{if(!targetPrediction||!targetPrediction.within_mechanical_samples||Math.abs(targetPrediction.lateral_mm)>3)return toast('目标未在中线上或不在实测范围内');el('pushTarget').value=Math.round(targetPrediction.push_mm);toast('已填入前推目标，尚未移动。核对后在机构区执行。')};
let referenceLoaded=false;
setInterval(()=>{refreshCalibration();if(state&&state.calibration&&!referenceLoaded){const c=state.calibration;el('boardOriginX').value=c.origin_x_mm;el('boardOriginY').value=c.origin_y_mm;el('planeHeight').value=c.height_mm;referenceLoaded=true}},1000);
