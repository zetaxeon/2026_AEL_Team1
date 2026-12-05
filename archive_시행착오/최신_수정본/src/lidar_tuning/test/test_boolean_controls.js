'use strict';
// Exercise actual UI event handlers without a browser/network or vehicle.
const fs=require('fs'), vm=require('vm'), assert=require('assert');
class Element {
  constructor(tag='div') {this.tag=tag;this.value='';this.children=[];this.handlers={};this.classList={toggle(){}};}
  append(...children){this.children.push(...children);}
  replaceChildren(...children){this.children=children;}
  setAttribute(key,value){this[key]=value;}
  addEventListener(name,fn){this.handlers[name]=fn;}
}
const elements=new Map();
const context=vm.createContext({
  document:{getElementById(id){if(!elements.has(id))elements.set(id,new Element());return elements.get(id);},
    createElement(tag){return new Element(tag);}},
  Option:function(text,value){const e=new Element('option');e.textContent=text;e.value=value;return e;},
  fetch:()=>new Promise(()=>{}), AbortSignal:{timeout:()=>undefined}, setInterval:()=>0,
  console, assert,
});
const app=fs.readFileSync(require('path').join(__dirname,'../lidar_tuning/web/app.js'),'utf8');
vm.runInContext(app,context);
vm.runInContext(`
state={node:'/gap_follow',kind:'gap',revision:'one',values:{use_gap_stability:true,gap_target_tau_s:.25},
 fields:[{key:'use_gap_stability',label:'틈 선택 안정화',group:'고급',boolean:true,unit:'',hint:''},
 {key:'gap_target_tau_s',label:'시간상수',group:'고급',unit:'s',min:.01,max:1,step:.01,hint:''}],
 readonly:[],can_apply:true,gate_cap:3.5,effective_cap:3.5,reason:''};
draft={...state.values};baseRevision=state.revision;online=true;
buildFields(state);update();
assert.equal(Object.keys(changed()).length,0);
assert.equal(inputs.use_gap_stability.number.tag,'select');
inputs.use_gap_stability.number.value='false';
inputs.use_gap_stability.number.handlers.change();
assert.strictEqual(changed().use_gap_stability,false);
assert.strictEqual(draft.use_gap_stability,false);
assert.strictEqual(inputs.use_gap_stability.number.value,'false');
assert.strictEqual(el('apply').disabled,false);
inputs.gap_target_tau_s.number.value='0.4';
inputs.gap_target_tau_s.number.handlers.input();
assert.strictEqual(changed().gap_target_tau_s,.4);
state.values={...draft};draft={...state.values};update();
assert.equal(Object.keys(changed()).length,0);
`,context);
console.log('Boolean control rendering, change events and grouped apply validation PASS');
