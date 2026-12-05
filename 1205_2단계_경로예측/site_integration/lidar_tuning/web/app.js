'use strict';
const el = id => document.getElementById(id);
let state = null, baseRevision = '', draft = {}, inputs = {}, busy = false, online = false;
let generation = 0, pollRunning = false;
const changed = () => state ? Object.fromEntries(Object.entries(draft).filter(([k,v]) =>
  k in state.values && (!Number.isFinite(v) || Math.abs(v - state.values[k]) > 1e-8))) : {};
const fmt = v => Number.isFinite(v) ? `${Number(v.toFixed(3))} m/s` : '확인 안 됨';
function message(text, error=false) { el('message').textContent=text; el('message').className='message'+(error?' error':''); }
async function request(path, body) {
  const response=await fetch(path,{method:body?'POST':'GET',cache:'no-store',
    headers:body?{'Content-Type':'application/json'}:{},body:body?JSON.stringify(body):undefined,
    signal:AbortSignal.timeout(7000)});
  const data=await response.json();
  if(!response.ok) throw new Error(data.error || '요청에 실패했습니다.');
  return data;
}
function edit(key,value) {
  draft[key]=value;
  const pair=inputs[key]; pair.number.value=Number.isFinite(value)?String(value):'';
  pair.range.value=value;
  update();
}
function buildFields(data) {
  el('controls').replaceChildren(); el('advancedControls').replaceChildren(); inputs={};
  for(const group of ['속도','조향','코너 진입','회피','고급']) {
    const fields=data.fields.filter(f=>f.group===group && f.key in data.values);
    if(!fields.length) continue;
    let grid;
    if(group==='고급') grid=el('advancedControls');
    else {
      const section=document.createElement('section'); section.className='control-group';
      const title=document.createElement('h2'); title.className='group-title';title.textContent=group;
      grid=document.createElement('div');grid.className='grid';section.append(title,grid);el('controls').append(section);
    }
    for(const f of fields) {
      const card=document.createElement('article');card.className='field';
      const top=document.createElement('div');top.className='field-top';
      const label=document.createElement('label');label.className='field-title';label.htmlFor='n-'+f.key;label.textContent=f.label;
      const wrap=document.createElement('div');wrap.className='number-wrap';
      const number=document.createElement('input');number.type='number';number.id='n-'+f.key;
      const range=document.createElement('input');range.type='range';range.setAttribute('aria-label',f.label);
      for(const i of [number,range]) { i.min=f.min;i.max=f.max;i.step=f.step;i.value=draft[f.key]; }
      const unit=document.createElement('span');unit.className='unit';unit.textContent=f.unit;
      wrap.append(number,unit);top.append(label,wrap);
      const bounds=document.createElement('div');bounds.className='range-bounds';
      const lo=document.createElement('span'),hi=document.createElement('span');lo.textContent=f.min;hi.textContent=f.max;bounds.append(lo,hi);
      const hint=document.createElement('p');hint.textContent=f.hint;
      const applied=document.createElement('p');applied.className='applied';
      card.append(top,range,bounds,hint,applied);grid.append(card);
      inputs[f.key]={card,number,range,applied,field:f};
      number.addEventListener('input',()=>edit(f.key,number.value===''?NaN:Number(number.value)));
      range.addEventListener('input',()=>edit(f.key,Number(range.value)));
    }
  }
}
function update() {
  if(!state) return;
  const changes=changed(),count=Object.keys(changes).length;
  let invalid=false;
  for(const [key,pair] of Object.entries(inputs)) {
    const v=draft[key],f=pair.field;
    const bad=!Number.isFinite(v)||v<f.min||v>f.max||Boolean(f.integer&&!Number.isInteger(v));
    invalid ||= bad;
    pair.card.classList.toggle('dirty',key in changes||!Number.isFinite(v));
    pair.card.classList.toggle('invalid',bad);
    pair.applied.textContent=`적용 중 ${state.values[key]} ${f.unit}`+(state.readonly.includes(key)?' · 읽기 전용 / 기능 꺼짐':'');
    for(const i of [pair.number,pair.range]) i.disabled=busy||!online||state.readonly.includes(key);
  }
  if(draft.min_speed>draft.max_speed) invalid=true;
  const conflict=count>0&&state.revision!==baseRevision;
  el('dirtyCount').textContent=count?`${count}개 항목 변경 대기`:'변경 사항 없음';
  el('applyReason').textContent=conflict?'외부에서 값이 바뀌었습니다. 현재값을 다시 읽어 주세요.':invalid?'입력 범위와 최고속도·감속 하한을 확인해 주세요.':state.reason;
  el('apply').disabled=busy||!online||!count||invalid||conflict||!state.can_apply;
  el('undo').disabled=busy||!online||count>0||!state.can_undo||!state.can_apply;
  el('save').disabled=busy||!online||count>0||invalid||!el('profileName').value.trim();
  el('load').disabled=busy||!online||!el('profiles').value;
  el('target').disabled=busy||count>0;
  el('controllerCap').textContent=fmt(state.controller_cap??state.values.max_speed);
  el('gateCap').textContent=fmt(state.gate_cap);
  el('effectiveCap').textContent=fmt(state.effective_cap);
}
function paint(data,reset=false) {
  if(!data.connected && !data.node) throw new Error(data.error || '주행기를 찾지 못했습니다.');
  const rebuild=!state||state.node!==data.node||state.kind!==data.kind;
  const hasDraft=state&&Object.keys(changed()).length>0;
  state=data; online=true;
  if(reset||rebuild||!hasDraft) {draft={...data.values};baseRevision=data.revision;}
  if(rebuild||reset) buildFields(data);
  else if(!hasDraft)for(const [key,pair] of Object.entries(inputs)) {
    pair.number.value=draft[key];pair.range.value=draft[key];
  }
  const target=el('target');
  target.replaceChildren(...data.targets.map(t=>new Option(`${t.kind==='multistage'?'2단계 경로 예측':(t.kind==='preview'?'경로 예측':'Gap Follow')} · ${t.node}`,t.node)));
  target.value=data.node;
  el('modeBadge').textContent=data.demo?'데모 · 실차 미연결':'ROS 연결';el('modeBadge').className='badge'+(data.demo?' demo':'');
  el('connection').textContent=data.demo?'화면 조작용 가상 주행기':data.node+' · 현재값 수신';
  el('notice').textContent=data.notice || '정지 상태에서 값을 적용하세요. 주행 시작은 기존 조이스틱으로 조작합니다.';
  el('notice').className='notice'+(data.demo?' demo':'');
  const selected=el('profiles').value;
  el('profiles').replaceChildren(new Option(data.profiles.length?'저장된 설정 선택':'아직 저장된 설정이 없어요',''),
    ...data.profiles.map(p=>new Option(p.name,p.name)));
  el('profiles').value=selected;
  update();
}
function offline(error) {
  online=false;el('modeBadge').textContent='연결 끊김';el('modeBadge').className='badge';
  el('notice').textContent=error.message;el('notice').className='notice error';
  el('connection').textContent='값 변경을 잠시 막았습니다. 연결 후 다시 읽어 주세요.';
  for(const id of ['apply','undo','save','load'])el(id).disabled=true;
  if(state)update();
}
async function poll(reset=false,node='') {
  if(busy||pollRunning)return;
  pollRunning=true;const current=++generation;
  try {const target=node||state?.node||'';
    const data=await request('/api/state'+(target?'?node='+encodeURIComponent(target):''));
    if(current===generation)paint(data,reset);
  }catch(error){offline(error);}finally{pollRunning=false;}
}
async function action(kind,extra={}) {
  if(!state||busy)return;
  busy=true;generation++;update();
  try {
    const data=await request('/api/'+kind,{node:state.node,revision:baseRevision,...extra});
    paint(data.state,true);message(data.message+(data.path?' '+data.path:''));
  }catch(error){message(error.message,true);}
  finally {busy=false;update();}
}
el('apply').addEventListener('click',()=>action('apply',{changes:changed()}));
el('undo').addEventListener('click',()=>action('undo'));
el('save').addEventListener('click',()=>action('save',{name:el('profileName').value.trim()}));
el('refresh').addEventListener('click',()=>{message('');poll(true);});
el('target').addEventListener('change',()=>{message('');poll(true,el('target').value);});
el('profileName').addEventListener('input',update);el('profiles').addEventListener('change',update);
el('load').addEventListener('click',()=>{
  const profile=state.profiles.find(p=>p.name===el('profiles').value);if(!profile)return;
  for(const [key,value] of Object.entries(profile.values))if(inputs[key]&&!state.readonly.includes(key))edit(key,value);
  message('설정을 불러왔습니다. 변경 적용을 눌러 반영하세요.');
});
poll();setInterval(()=>poll(),1500);

let runtimeBusy=false, runtimePolling=false, lastRuntime=null, versionDraft='';
function paintRuntime(data) {
  lastRuntime=data;
  const choices=data.versions||[];
  if(!versionDraft||!choices.some(v=>v.id===versionDraft))versionDraft=data.version_id||'';
  const picker=el('codeVersion');
  const signature=JSON.stringify(choices.map(v=>[v.id,v.label,v.ready]));
  if(picker.dataset.signature!==signature){
    picker.replaceChildren(...choices.map(v=>{const o=new Option(v.label,v.id);o.disabled=!v.ready;return o;}));
    picker.dataset.signature=signature;
  }
  picker.value=versionDraft;
  const selected=choices.find(v=>v.id===versionDraft);
  el('currentCode').textContent=data.version_label?'선택된 코드: '+data.version_label:'코드 버전 전환 없음';
  el('codeDescription').textContent=selected?(selected.reason||selected.description):'';
  const codeLocked=!data.enabled||runtimeBusy||data.busy||data.running||data.external_running;
  picker.disabled=codeLocked||!choices.length;
  el('switchCode').disabled=codeLocked||!selected?.ready||versionDraft===data.version_id;
  const labels={starting:'주행기를 켜는 중…',running:'실행 중 · RB 자율주행 / LB 수동조작',stopping:'모터 정지 확인 · 녹화 종료 중…',stopped:'꺼져 있음'};
  el('runtimeStatus').textContent=data.enabled?(data.error||(data.external_running?'다른 수동주행 실행 중 · 현재 실행 유지':labels[data.phase])||'상태 확인 중'):'이 연결에서는 실행 버튼을 지원하지 않습니다.';
  el('startDrive').disabled=!data.enabled||runtimeBusy||data.busy||data.running||data.external_running;
  el('stopDrive').disabled=!data.enabled||runtimeBusy||data.busy||!data.running;
}
async function pollRuntime() {
  if(runtimePolling)return;runtimePolling=true;
  try{paintRuntime(await request('/api/runtime'));}
  catch(error){el('runtimeStatus').textContent='실행 상태를 확인하지 못했습니다.';el('startDrive').disabled=true;el('stopDrive').disabled=true;}
  finally{runtimePolling=false;}
}
async function runtimeAction(action) {
  if(runtimeBusy)return;runtimeBusy=true;if(lastRuntime)paintRuntime(lastRuntime);
  try{
    const data=await request('/api/'+action,{});paintRuntime(data);
    message(action==='start'?'주행기를 켜고 있습니다. RB와 LB를 놓은 상태에서 기다려 주세요.':'주행기를 끄고 있습니다. 정지 명령과 녹화 종료를 확인합니다.');
    if(action==='start'){state=null;draft={};generation++;}
  }catch(error){message(error.message,true);}
  finally{runtimeBusy=false;await pollRuntime();await poll(true);}
}
el('startDrive').addEventListener('click',()=>runtimeAction('start'));
el('stopDrive').addEventListener('click',()=>runtimeAction('stop'));
pollRuntime();setInterval(pollRuntime,1000);

let cornerState=null, cornerBusy=false, cornerPolling=false, cornerDirty=false;
function paintCornerLimit(data) {
  cornerState=data;
  const value=el('cornerLimitValue');
  if(!cornerDirty && Number.isFinite(data.value)) value.value=data.value;
  value.disabled=cornerBusy||!data.can_save;
  el('saveCornerLimit').disabled=cornerBusy||!data.can_save||!cornerDirty||!Number.isFinite(value.valueAsNumber)||value.valueAsNumber<.1||value.valueAsNumber>5;
  el('cornerLimitStatus').textContent=Number.isFinite(data.value)?`다음 실행 설정 ${data.value} m/s · ${(data.value*3.6).toFixed(2)} km/h`:'설정 확인 불가';
  el('cornerLimitHint').textContent=Number.isFinite(data.enter_angle_deg)?`조향 ${data.enter_angle_deg.toFixed(1)}° 초과에서 감속, ${data.exit_angle_deg.toFixed(1)}° 이하 ${data.release_delay}초 후 해제. `+(data.can_save?data.reason:'주행기를 끈 뒤 저장할 수 있습니다.'):data.reason;
}
async function pollCornerLimit() {
  if(cornerBusy||cornerPolling)return;cornerPolling=true;
  try{paintCornerLimit(await request('/api/corner-limit'));}
  catch(error){cornerState=null;el('cornerLimitStatus').textContent=error.message;el('saveCornerLimit').disabled=true;el('cornerLimitValue').disabled=true;}
  finally{cornerPolling=false;}
}
el('cornerLimitValue').addEventListener('input',()=>{cornerDirty=true;if(cornerState)paintCornerLimit(cornerState);});
el('saveCornerLimit').addEventListener('click',async()=>{
  if(!cornerState||cornerBusy)return;
  const payload={value:el('cornerLimitValue').valueAsNumber,revision:cornerState.revision};
  cornerBusy=true;paintCornerLimit(cornerState);
  try{const data=await request('/api/corner-limit',payload);cornerDirty=false;paintCornerLimit(data);message('코너 한계속도를 저장했습니다. 다음 주행기 실행부터 수동·자율주행 모두에 적용됩니다.');}
  catch(error){cornerDirty=false;message(error.message,true);}
  finally{cornerBusy=false;await pollCornerLimit();}
});
pollCornerLimit();setInterval(pollCornerLimit,1500);

el('codeVersion').addEventListener('change',()=>{versionDraft=el('codeVersion').value;if(lastRuntime)paintRuntime(lastRuntime);});
el('switchCode').addEventListener('click',async()=>{
  if(runtimeBusy||!lastRuntime)return;
  runtimeBusy=true;paintRuntime(lastRuntime);
  try{
    const data=await request('/api/code-version',{version_id:versionDraft,revision:lastRuntime.version_revision});
    versionDraft=data.version_id;state=null;draft={};inputs={};online=false;generation++;
    el('controls').replaceChildren();el('advancedControls').replaceChildren();
    for(const id of ['controllerCap','gateCap','effectiveCap'])el(id).textContent='—';
    paintRuntime(data);message('코드를 전환했습니다. 주행기 켜기를 누르면 선택한 코드와 저장 설정으로 시작합니다.');
    cornerDirty=false;await pollCornerLimit();
  }catch(error){message(error.message,true);}
  finally{runtimeBusy=false;await pollRuntime();}
});
