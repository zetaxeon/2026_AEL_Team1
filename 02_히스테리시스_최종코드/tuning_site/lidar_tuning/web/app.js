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
      const titleWrap=document.createElement('div');titleWrap.className='field-title-wrap';
      const label=document.createElement('label');label.className='field-title';label.htmlFor='n-'+f.key;label.textContent=f.label;
      const keyTag=document.createElement('code');keyTag.className='field-key';keyTag.textContent=f.key;
      titleWrap.append(label,keyTag);
      const wrap=document.createElement('div');wrap.className='number-wrap';
      const number=document.createElement('input');number.type='number';number.id='n-'+f.key;
      const range=document.createElement('input');range.type='range';range.setAttribute('aria-label',f.label);
      for(const i of [number,range]) { i.min=f.min;i.max=f.max;i.step=f.step;i.value=draft[f.key]; }
      const unit=document.createElement('span');unit.className='unit';unit.textContent=f.unit;
      wrap.append(number,unit);top.append(titleWrap,wrap);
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
  if(typeof renderChecklist==='function')renderChecklist();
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

let batteryBusy=false,batteryPolling=false;
function paintBattery(data) {
  el('readBattery').disabled=batteryBusy||!data.can_read;
  el('batteryVoltage').textContent=data.fresh&&Number.isFinite(data.voltage_v)?`${data.voltage_v.toFixed(1)} V`:'—';
  el('batteryPercent').textContent=data.fresh&&Number.isFinite(data.estimated_percent)?`약 ${data.estimated_percent}%`:'—';
  const age=Number.isFinite(data.age_s)?Math.round(data.age_s):null;
  el('batteryStatus').textContent=data.fresh?(data.voltage_in_3s_range?(data.source==='idle_read'?`정지 상태에서 읽음 · ${age}초 전`:'VESC 실시간 수신 중'):'3S 기준 범위를 벗어났습니다. 배터리 종류를 확인해 주세요.'):(age===null?'전압 대기 · 주행 중 자동 갱신 / 정지 상태에서는 전압 확인':`전압 수신 끊김 · 마지막 ${data.voltage_v.toFixed(1)}V (${age}초 전)`);
}
async function pollBattery() {
  if(batteryPolling||batteryBusy)return;batteryPolling=true;
  try{paintBattery(await request('/api/battery'));}
  catch(error){el('batteryVoltage').textContent='—';el('batteryPercent').textContent='—';el('batteryStatus').textContent='배터리 연결 상태를 확인하지 못했습니다.';el('readBattery').disabled=true;}
  finally{batteryPolling=false;}
}
el('readBattery').addEventListener('click',async()=>{
  if(batteryBusy)return;batteryBusy=true;el('readBattery').disabled=true;
  try{paintBattery(await request('/api/battery/read',{}));}
  catch(error){el('batteryStatus').textContent=error.message;message(error.message,true);}
  finally{batteryBusy=false;await pollBattery();}
});
pollBattery();setInterval(pollBattery,1000);


let checklistData=null, checklistBusy=false;
const CHECKLIST_STATUS_LABELS={pending:'미검증',testing:'테스트 중',passed:'실차 적합',rejected:'부적합'};
function renderChecklist(){
  const grid=el('checklistGrid');
  const summaryEl=el('checklistSummary');
  if(!grid||!checklistData)return;
  const items=checklistData.items||[];
  const sum=checklistData.summary||{total:items.length,passed:0,testing:0};
  summaryEl.textContent=`적합 ${sum.passed}/${sum.total} · 테스트 중 ${sum.testing}개`;
  const tabBadge=el('checklistTabBadge');
  if(tabBadge)tabBadge.textContent=`${sum.passed}/${sum.total}`;
  const activeId=lastRuntime?.version_id||'';
  const codeLocked=!lastRuntime?.enabled||runtimeBusy||lastRuntime?.busy||lastRuntime?.running||lastRuntime?.external_running;
  const focused=document.activeElement;
  const focusNoteId=focused&&focused.classList?.contains('check-note-input')?focused.dataset.versionId:null;
  const focusPos=focusNoteId?[focused.selectionStart,focused.selectionEnd]:null;
  const draftNotes={};
  grid.querySelectorAll('.check-note-input').forEach(inp=>{if(inp.dataset.dirty==='1')draftNotes[inp.dataset.versionId]=inp.value;});
  grid.replaceChildren(...items.map(item=>{
    const card=document.createElement('article');
    card.className='check-card status-'+item.status+(item.id===activeId?' active-version':'');
    card.dataset.versionId=item.id;

    const head=document.createElement('div');head.className='check-head';
    const titleWrap=document.createElement('div');titleWrap.className='check-title-wrap';
    const h3=document.createElement('h3');h3.textContent=item.label;
    const badges=document.createElement('div');badges.className='check-badges';
    const tier=document.createElement('span');tier.className='tier-pill tone-'+(item.tier_tone||'alt');tier.textContent=item.tier;
    badges.append(tier);
    if(item.id===activeId){
      const cur=document.createElement('span');cur.className='tier-pill tone-active';cur.textContent='현재 선택됨';
      badges.append(cur);
    }
    titleWrap.append(h3,badges);

    const statusSel=document.createElement('select');
    statusSel.className='check-status';
    statusSel.setAttribute('aria-label',item.label+' 검증 상태');
    statusSel.dataset.versionId=item.id;
    Object.entries(CHECKLIST_STATUS_LABELS).forEach(([val,lbl])=>statusSel.append(new Option(lbl,val,false,item.status===val)));
    statusSel.disabled=checklistBusy;
    head.append(titleWrap,statusSel);

    const desc=document.createElement('p');desc.className='check-desc';desc.textContent=item.summary||item.description;

    const tags=document.createElement('div');tags.className='check-tags';
    (item.tags||[]).forEach(t=>{const s=document.createElement('span');s.className='feature-tag';s.textContent=t;tags.append(s);});

    const list=document.createElement('ul');list.className='check-list';
    const checkedSet=new Set(item.checked||[]);
    (item.checks||[]).forEach(c=>{
      const li=document.createElement('li');
      const lab=document.createElement('label');lab.className=checkedSet.has(c.id)?'done':'';
      const cb=document.createElement('input');cb.type='checkbox';cb.checked=checkedSet.has(c.id);
      cb.dataset.versionId=item.id;cb.dataset.checkId=c.id;cb.disabled=checklistBusy;
      const txt=document.createElement('span');txt.textContent=c.text;
      lab.append(cb,txt);li.append(lab);list.append(li);
    });

    const noteRow=document.createElement('div');noteRow.className='check-note-row';
    const noteIn=document.createElement('input');noteIn.type='text';noteIn.className='check-note-input';
    noteIn.maxLength=200;noteIn.placeholder='현장 메모 (예: 직선 안정, 코너 약간 밀림)';
    noteIn.dataset.versionId=item.id;
    if(draftNotes[item.id]!==undefined){noteIn.value=draftNotes[item.id];noteIn.dataset.dirty='1';}
    else{noteIn.value=item.note||'';noteIn.dataset.dirty='0';}
    const saveBtn=document.createElement('button');saveBtn.type='button';saveBtn.className='secondary check-save-note';
    saveBtn.textContent='메모 저장';saveBtn.dataset.versionId=item.id;saveBtn.disabled=checklistBusy;
    noteRow.append(noteIn,saveBtn);

    const foot=document.createElement('div');foot.className='check-foot';
    const prog=document.createElement('small');
    prog.textContent=`체크 ${checkedSet.size}/${(item.checks||[]).length}`;
    const swBtn=document.createElement('button');swBtn.type='button';swBtn.className='secondary check-switch-btn';
    swBtn.dataset.versionId=item.id;
    swBtn.textContent=item.id===activeId?'현재 선택된 코드':'이 코드로 전환';
    swBtn.disabled=codeLocked||!item.ready||item.id===activeId;
    foot.append(prog,swBtn);

    card.append(head,desc,tags,list,noteRow,foot);
    return card;
  }));
  if(focusNoteId){
    const restored=grid.querySelector(`.check-note-input[data-version-id="${focusNoteId}"]`);
    if(restored){restored.focus();if(focusPos)restored.setSelectionRange(focusPos[0],focusPos[1]);}
  }
}
async function pollChecklist(){
  try{checklistData=await request('/api/checklist');renderChecklist();}
  catch(error){const s=el('checklistSummary');if(s)s.textContent='체크리스트를 불러오지 못했습니다.';}
}
async function updateChecklist(payload,okMsg){
  if(checklistBusy)return;checklistBusy=true;renderChecklist();
  try{
    checklistData=await request('/api/checklist',payload);
    if(okMsg)message(okMsg);
  }catch(error){message(error.message,true);}
  finally{checklistBusy=false;renderChecklist();}
}
const checklistGridEl=el('checklistGrid');
if(checklistGridEl){
  checklistGridEl.addEventListener('change',e=>{
    const t=e.target;
    if(t.matches('input[type="checkbox"][data-version-id]')){
      const vid=t.dataset.versionId;
      const item=(checklistData?.items||[]).find(i=>i.id===vid);
      if(!item)return;
      const next=new Set(item.checked||[]);
      if(t.checked)next.add(t.dataset.checkId);else next.delete(t.dataset.checkId);
      const nextStatus=(item.status==='pending'&&next.size>0)?'testing':item.status;
      updateChecklist({version_id:vid,checked:[...next],status:nextStatus});
    }else if(t.matches('select.check-status[data-version-id]')){
      updateChecklist({version_id:t.dataset.versionId,status:t.value},'검증 상태를 저장했습니다.');
    }
  });
  checklistGridEl.addEventListener('input',e=>{
    if(e.target.matches('.check-note-input'))e.target.dataset.dirty='1';
  });
  checklistGridEl.addEventListener('keydown',e=>{
    if(e.key==='Enter'&&e.target.matches('.check-note-input')){
      e.preventDefault();
      e.target.dataset.dirty='0';
      updateChecklist({version_id:e.target.dataset.versionId,note:e.target.value},'현장 메모를 저장했습니다.');
    }
  });
  checklistGridEl.addEventListener('click',async e=>{
    const saveBtn=e.target.closest('.check-save-note');
    if(saveBtn){
      const vid=saveBtn.dataset.versionId;
      const inp=checklistGridEl.querySelector(`.check-note-input[data-version-id="${vid}"]`);
      if(inp){inp.dataset.dirty='0';updateChecklist({version_id:vid,note:inp.value},'현장 메모를 저장했습니다.');}
      return;
    }
    const swBtn=e.target.closest('.check-switch-btn');
    if(swBtn&&lastRuntime&&!runtimeBusy){
      const vid=swBtn.dataset.versionId;
      runtimeBusy=true;versionDraft=vid;paintRuntime(lastRuntime);
      try{
        const data=await request('/api/code-version',{version_id:vid,revision:lastRuntime.version_revision});
        versionDraft=data.version_id||'';paintRuntime(data);cornerDirty=false;
        message('주행 코드를 전환했습니다. 다음 주행기 실행부터 선택한 코드가 실행됩니다.');
        await pollCornerLimit();
      }catch(error){message(error.message,true);}
      finally{runtimeBusy=false;await pollRuntime();await pollChecklist();}
    }
  });
  pollChecklist();
}


function setActiveTab(name){
  const isChecklist=name==='checklist';
  const btnT=el('tabBtnTuning'), btnC=el('tabBtnChecklist');
  const panT=el('tabPanelTuning'), panC=el('tabPanelChecklist');
  if(!btnT||!btnC||!panT||!panC)return;
  btnT.classList.toggle('active',!isChecklist);
  btnC.classList.toggle('active',isChecklist);
  btnT.setAttribute('aria-selected',String(!isChecklist));
  btnC.setAttribute('aria-selected',String(isChecklist));
  panT.hidden=isChecklist;
  panC.hidden=!isChecklist;
  try{sessionStorage.setItem('lidar_active_tab',isChecklist?'checklist':'tuning');}catch(_){}
}
document.querySelectorAll('.page-tab').forEach(btn=>{
  btn.addEventListener('click',()=>setActiveTab(btn.dataset.tab));
});
try{
  const savedTab=sessionStorage.getItem('lidar_active_tab');
  if(savedTab==='checklist')setActiveTab('checklist');
}catch(_){}

/* === Camera Speed Live Tuning Panel === */
(function initCameraSpeedPanel() {
  const sp = document.getElementById('camSpeedInput');
  const mn = document.getElementById('camMinSpeedInput');
  const ac = document.getElementById('camAccelInput');
  const dc = document.getElementById('camDecelInput');
  const btn = document.getElementById('applyCamSpeed');
  const st = document.getElementById('camSpeedStatus');
  if (!sp || !mn || !ac || !dc || !btn) return;

  function syncLabels() {
    document.getElementById('camSpeedVal').textContent = Number(sp.value).toFixed(2);
    document.getElementById('camMinSpeedVal').textContent = Number(mn.value).toFixed(2);
    document.getElementById('camAccelVal').textContent = Number(ac.value).toFixed(1);
    document.getElementById('camDecelVal').textContent = Number(dc.value).toFixed(1);
  }
  [sp, mn, ac, dc].forEach((el) => el.addEventListener('input', syncLabels));

  async function loadCamSpeed() {
    try {
      const r = await fetch('/api/camera-speed');
      const d = await r.json();
      if (d && d.values) {
        sp.value = d.values.speed;
        mn.value = d.values.min_speed;
        ac.value = d.values.accel;
        dc.value = d.values.decel;
        syncLabels();
        if (st) st.textContent = `현재 저장값: 직선 ${Number(d.values.speed).toFixed(2)} / 커브 ${Number(d.values.min_speed).toFixed(2)} m/s`;
      }
    } catch (e) {
      if (st) st.textContent = '카메라 속도 읽기 실패';
    }
  }

  btn.addEventListener('click', async () => {
    btn.disabled = true;
    if (st) st.textContent = '적용 중...';
    try {
      const r = await fetch('/api/camera-speed', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          speed: Number(sp.value),
          min_speed: Number(mn.value),
          accel: Number(ac.value),
          decel: Number(dc.value),
        }),
      });
      const d = await r.json();
      if (d && d.values) {
        sp.value = d.values.speed;
        mn.value = d.values.min_speed;
        ac.value = d.values.accel;
        dc.value = d.values.decel;
        syncLabels();
        if (st) st.textContent = `${d.message || '적용 완료'} (직선 ${Number(d.values.speed).toFixed(2)} / 커브 ${Number(d.values.min_speed).toFixed(2)} m/s)`;
      }
    } catch (e) {
      if (st) st.textContent = '적용 실패: ' + e;
    } finally {
      btn.disabled = false;
    }
  });

  loadCamSpeed();
})();


(function initGapDriverToggle() {
  const bOrig = document.getElementById('btn-driver-original');
  const bHyst = document.getElementById('btn-driver-hysteresis');
  const st = document.getElementById('gap-driver-status');
  if (!bOrig || !bHyst) return;
  function render(mode, live) {
    const isH = (mode === 'hysteresis');
    bOrig.classList.toggle('primary', !isH);
    bHyst.classList.toggle('primary', isH);
    if (st) st.textContent = (isH ? '히스테리시스 ON (0.40)' : '개야무짐 원본 (OFF)') + (live === false ? ' · 대기' : '');
  }
  async function load() {
    try {
      const r = await fetch('/api/gap-driver');
      const d = await r.json();
      if (d && d.mode) render(d.mode, true);
    } catch (e) {}
  }
  async function setMode(mode) {
    bOrig.disabled = bHyst.disabled = true;
    if (st) st.textContent = '전환 중...';
    try {
      const r = await fetch('/api/gap-driver', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ mode }),
      });
      const d = await r.json();
      render(d.mode || mode, d.live_applied);
    } catch (e) {
      if (st) st.textContent = '전환 오류';
    } finally {
      bOrig.disabled = bHyst.disabled = false;
    }
  }
  bOrig.addEventListener('click', () => setMode('original'));
  bHyst.addEventListener('click', () => setMode('hysteresis'));
  load();
})();
