// Exercise actual slider controls and serialization with a small DOM fixture.
const fs=require('fs'),vm=require('vm'),assert=require('assert');
class Element {
  constructor(tag){this.tag=tag;this.children=[];this.dataset={};this.style={};this.value=''}
  set value(value){this._value=String(value)}
  get value(){return this._value}
  set innerHTML(value){this.children=[]}
  setAttribute(){}
  append(...elements){this.children.push(...elements)}
  querySelectorAll(selector){const all=this.children.flatMap(e=>[e,...e.querySelectorAll('*')]);return selector==='*'?all:all.filter(e=>selector==='.thresholdGrid'?e.className==='thresholdGrid':e.tag==='input'&&e.dataset.thresholdValue)}
}
const fields={thresholdBands:new Element('div'),thresholdStatus:new Element('span'),thresholdColor:{value:'1'}};
const source=fs.readFileSync(__dirname+'/fine_calibration_ui.js','utf8');
const part=source.slice(source.indexOf('function renderThresholdBands('),source.indexOf('async function refreshThresholdPreview('));
const scope={document:{createElement:tag=>new Element(tag)},$:id=>fields[id],colorNames:{'1':'红'}};
vm.createContext(scope);vm.runInContext(part,scope);
const bands=[[[0,80,50],[10,255,255]],[[170,80,50],[180,255,255]]];
scope.renderThresholdBands(bands);
assert.equal(JSON.stringify(scope.thresholdValues()),JSON.stringify(bands));
const [slider,input]=fields.thresholdBands.children[0].children[0].children;
slider.value='5';slider.oninput();assert.equal(input.value,'5');
input.value='3';input.oninput();assert.equal(slider.value,'3');
assert.equal(scope.thresholdValues()[0][0][0],3);
input.value='181';assert.throws(()=>scope.thresholdValues());
input.value='11';assert.throws(()=>scope.thresholdValues());
console.log('HSV sliders: paired values, two red bands, valid serialization and bounds');
