// Exercise the actual freeze and pointer handlers, including letterboxing.
const fs=require('fs'),vm=require('vm'),assert=require('assert');
const source=fs.readFileSync(__dirname+'/color_threshold_ui.js','utf8');
const elements={};
const $=id=>elements[id]||(elements[id]={style:{},textContent:'',
  getBoundingClientRect:()=>({left:100,top:50,width:960,height:480}),
  setPointerCapture:id=>{elements[id+'-captured']=true}});
const scope={$,...{attempt:fn=>fn(),post:async()=>({frame_id:'test-frame'}),
  clearPreview:()=>{},refreshThresholdPreview:async()=>{},drawGrid:()=>{},message:()=>{}}};
vm.createContext(scope);
vm.runInContext('let thresholdRoi=null,thresholdRoiStart=null,thresholdRoiMode=false,frozenId=null,thresholdGeneration=0;',scope);
vm.runInContext(source.slice(source.indexOf('function resetThresholdRoi'),source.indexOf('function clearPreview')),scope);
vm.runInContext(source.slice(source.indexOf('function imageFrame'),source.indexOf('function drawGrid')),scope);
vm.runInContext(source.slice(source.indexOf("$('freezeFrame').onclick"),source.indexOf("$('liveFrame').onclick")),scope);
vm.runInContext(source.slice(source.indexOf('function thresholdPoint'),source.indexOf('function thresholdSampleRequest')),scope);
const event=(x,y,button=0)=>({clientX:x,clientY:y,button,pointerId:7,preventDefault(){this.prevented=true}});
(async()=>{
  await $('freezeFrame').onclick();
  assert.equal(vm.runInContext('thresholdRoiMode',scope),true);
  assert.equal($('frozen').draggable,false);
  const start=event(300,100);$('frozen').onpointerdown(start);
  assert(start.prevented);
  $('frozen').onpointermove(event(490,210));$('frozen').onpointerup(event(490,210));
  assert.equal(vm.runInContext('JSON.stringify(thresholdRoi)',scope),JSON.stringify({x:40,y:50,width:190,height:110}));
  $('frozen').onpointerdown(event(600,350));$('frozen').onpointerup(event(300,100));
  assert.equal(vm.runInContext('JSON.stringify(thresholdRoi)',scope),JSON.stringify({x:40,y:50,width:300,height:250}));
  $('frozen').onpointerdown(event(100,100)); // Letterbox: do not start selection.
  assert.equal(vm.runInContext('thresholdRoiStart',scope),null);
  $('frozen').onpointerdown(event(300,100,2));
  assert.equal(vm.runInContext('thresholdRoiStart',scope),null);
  $('frozen').onpointerdown(event(300,100));$('frozen').onpointercancel();
  assert.equal(vm.runInContext('thresholdRoiStart',scope),null);
  const drag=event(300,100);$('frozen').ondragstart(drag);assert(drag.prevented);
  console.log('Threshold drag: freeze activates selection, image drag disabled, scaled/reverse ROI and cancellation pass');
})().catch(e=>{console.error(e);process.exitCode=1});
