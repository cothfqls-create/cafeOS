const $=id=>document.getElementById(id);
let state={},busy=false,bringupBusy=false,gripperPrefsLoaded=false,refreshing=false,armPending=false,heartbeatActive=false,approvalRevision=0,heldJog=null,gripperBusy=false;
const setKeyboardEnabled=enabled=>{ $('armed').checked=enabled; sessionStorage.setItem('keyboardEnabled',enabled?'1':'0'); };
setKeyboardEnabled(sessionStorage.getItem('keyboardEnabled')==='1');
const api=async(path,body)=>{const r=await fetch('/api/'+path,body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});return r.json()};
const notify=m=>{$('notice').textContent=m};
const motionFeedback=m=>{$('motionFeedback').textContent=m};
const executionApproved=()=>heartbeatActive&&state.motion_enabled;
const updateApprovalDisplay=()=>{
 const approved=executionApproved();
 const reason=(state.motion_blockers||[]).join(' · ')||state.disarm_reason||'실행 승인 필요';
 $('armMotion').textContent=approved?'수동 승인됨':'수동 조종 승인';
 $('armMotion').disabled=approved||armPending||!state.connected||$('planOnly').checked;
 if(isMoveItAction()){
  const info=state.finite_motion_active?'접수한 목표 이동 중 · 탭 전환 후에도 계속 · 정지 요청은 Esc':
   actionPending?'요청 처리 중':!state.connected?'연결 대기':$('planOnly').checked?'계획 전용':
   state.control_mode!=='normal'?'컨트롤러 제한 모드 · 실행 차단':
   state.motion_blockers?.length?state.motion_blockers.join(' · '):
   state.motion_enabled?'수동 승인 해제 대기':review?'검토한 목표 1회 실행 가능':'목표 설정 대기';
  $('motionStatus').textContent='MoveIt 자동 제어 · '+info;
  return;
 }
 $('motionStatus').textContent=(selectedAction==='manual'?'연속 수동 조종 · ':'목표 동작 · ')+(state.control_mode==='trial'?'초기 ±5 mm 시험 · ':'')+(state.finite_motion_active?'지시된 목표 이동 실행 중 · Cancel/Esc로 중지':$('planOnly').checked?'계획 전용 · 실물 이동 없음':approved?'실물 실행 승인 활성':'실물 실행 중지 · '+reason);
};

const command=async(path,body={})=>{try{const r=await api(path,body);notify(r.message);return r}catch(e){notify(String(e))}};
const fmt=x=>typeof x==='number'&&Number.isFinite(x)?x.toFixed(2):'N/A';
const values=(el,items)=>{el.replaceChildren(...items.map(([k,v])=>{const d=document.createElement('div'),b=document.createElement('b');d.append(k);b.textContent=v;d.append(b);return d}))};
const jointRows=Array.from({length:6},(_,i)=>{
 const row=document.createElement('div');row.className='joint-target';
 const name=document.createElement('label');name.textContent='J'+(i+1);name.htmlFor='jointTarget'+i;
 const actual=document.createElement('span');actual.className='actual';actual.textContent='현재 —°';
 const input=document.createElement('input');input.id='jointTarget'+i;input.type='number';input.step='any';input.placeholder='목표 °';input.setAttribute('aria-label','J'+(i+1)+' 목표 각도');
 $('jointScope').add(new Option('J'+(i+1)+' 단독',String(i+1)));
 row.append(name,actual,input);$('jointTargets').append(row);
 return {actual,input};
});
let jointInputsInitialized=false;

const jointFeedback=message=>{$('jointFeedback').textContent=message};
function refreshJointTargets(){
 const ready=state.connected&&state.joints;
 for(const [i,row] of jointRows.entries()){
  const name='joint_'+(i+1),rad=state.joints?.[name],limits=state.joint_limits_deg?.[name];
  row.actual.textContent='현재 '+(Number.isFinite(rad)?(rad*180/Math.PI).toFixed(2):'—')+'°';
  if(limits){row.input.min=limits[0];row.input.max=limits[1]}
 }
 if(ready&&!jointInputsInitialized){copyJointTargets('current');jointInputsInitialized=true}
}
function copyJointTargets(source){
 const values=source==='home'?state.config?.home_joint_degrees:jointRows.map((_,i)=>state.joints?.['joint_'+(i+1)]*180/Math.PI);
 if(!values||!values.every(Number.isFinite)){jointFeedback('관절 데이터 수신 대기');return}
 jointRows.forEach((row,i)=>row.input.value=Number(values[i].toFixed(2)));
 invalidateReview();
 jointFeedback(source==='home'?'표준 Home 각도 입력 완료':'현재 각도 입력 완료');
}
$('jointCurrent').onclick=()=>copyJointTargets('current');
$('jointHomePreset').onclick=()=>copyJointTargets('home');
async function refresh(){if(refreshing)return;refreshing=true;const revision=approvalRevision;try{const next=await api('status');if(revision!==approvalRevision||armPending){next.motion_enabled=state.motion_enabled;next.disarm_reason=state.disarm_reason;}else if(heartbeatActive&&!next.motion_enabled){heartbeatActive=false;$('motionFeedback').textContent='실행 승인 해제 · '+(next.disarm_reason||next.motion_blockers?.join(' · ')||'상태 확인 필요');}state=next;if(!gripperPrefsLoaded&&state.config.gripper?.connection_verified){$('gripperId').value=state.config.gripper.device_id;$('gripperBaud').value=state.config.gripper.baud_rate;$('legacyFlange').checked=state.config.gripper.legacy_open;gripperPrefsLoaded=true}if(state.config.mode==='simulation'){document.querySelector('.badge').textContent='SIMULATION · 모의 실행';if(!state.attached){$('host').value='127.0.0.1';$('ns').value='e0509_sim'}}const items=[['Robot',state.connected?'연결 확인':state.ros_joint_fresh?'ROS 수신 · 실물 미확인':'연결 대기',state.connected],['Gripper',state.gripper_checking?'응답 확인 중':state.gripper_state?(state.gripper_state.partial?'모델 응답 · 일부 상태 미확인':'응답 확인'):state.gripper_error?'응답 실패':'미확인',!!state.gripper_state],['Camera',Object.values(state.cameras||{}).filter(camera=>camera.connected).length+'/2 수신',camerasReady()],['MoveIt 2',state.moveit?'서비스 확인':'대기',state.moveit],['ROS 2',state.ros_joint_fresh?'관절 수신 '+fmt(state.hz)+' Hz':'웹 노드 활성',state.ros]];
$('cards').replaceChildren(...items.map(([name,value,good])=>{const d=document.createElement('div');d.className='card';const s=document.createElement('small');s.textContent=name;const b=document.createElement('span');b.className=good?'good':'bad';b.textContent='● '+value;d.append(s,b);return d}));
values($('tcp'),['X mm','Y mm','Z mm','Rx °','Ry °','Rz °'].map((k,i)=>[k,fmt(state.network_verified?state.tcp?.[i]:null)]));
refreshJointTargets();
values($('joints'),Array.from({length:6},(_,i)=>{let k='joint_'+(i+1),x=state.joints?.[k],v=state.velocities?.[k];return ['J'+(i+1),fmt(x==null?null:x*180/Math.PI)+'° / '+fmt(v==null?null:v*180/Math.PI)+'°/s']}));
$('planning').textContent=state.planning;$('collision').textContent=state.planning.includes('성공')?(state.tool_model?.valid?'계획 단계 검사 완료 · 25 mm 충돌 모델':'계획 단계 검사 완료 · 모델 확인 필요'):'미평가';
for(const role of cameraRoles) updateCamera(role);
updateRecording();
const estimatedGap=state.gripper_state?.gap_mm_estimated;
$('gripperGapReadout').textContent=Number.isFinite(estimatedGap)?'현재 추정 '+estimatedGap.toFixed(1)+' mm':'현재 간격 — mm';
$('gripperFeedback').textContent=state.gripper_checking?'RS485 응답 확인 중…':state.gripper_error?'연결 실패 · '+state.gripper_error:state.gripper_state?(state.gripper_state.partial?'모델 응답 확인 · '+state.gripper_state.read_error:'그리퍼 실제 상태 확인 완료'):'Check Gripper로 실제 장치 응답을 확인하세요.';$('gripperStatus').textContent=JSON.stringify({flange:state.flange_config,gripper:state.gripper_state},null,2);$('robotstate').textContent=state.state_label+' / '+state.mode_label+' · Last Alarm '+(state.alarm?.index??'N/A');
const b=state.bringup||{};const labels={running:'실행 중',stopped:'중지',starting:'시작 중',stopping:'종료 중',restarting:'재시작 중',connecting:'연결 중',external_node:'외부 컨트롤러 실행 중',disabled:'시뮬레이션'};
$('bringupStatus').textContent='Bringup: '+(labels[b.state]||'확인 중')+(b.processes?.length?' · PID '+b.processes.map(p=>p.pid).join(', '):'')+' · '+(b.message||'');
$('robotConnect').disabled=bringupBusy||['starting','stopping','restarting','connecting'].includes(b.state);
$('connectionSummary').textContent=b.stage||(state.connected?'로봇 연결 확인 · '+state.state_label:'로봇 연결 대기 · '+(labels[b.state]||'확인 중'));
const phases=[['Bringup',b.controller],['TCP',state.network_verified||state.config.mode==='simulation'],['ROS',state.connected],['MoveIt',state.moveit],['Controller',state.action_ready&&state.controllers?.dsr_moveit_controller==='active'],['Servo',state.jog?.ready],['Gripper',!!state.gripper_state]];
$('connectionSteps').replaceChildren(...phases.map(([name,ready])=>{const span=document.createElement('span');span.className=ready?'phase ready':'phase';span.textContent=name+' · '+(ready?'확인':'대기');return span}));
$('stopBringup').disabled=bringupBusy||b.state!=='running'||b.processes?.length!==1;
$('restartBringup').disabled=$('stopBringup').disabled;
updateApprovalDisplay();
if(review&&!matchesStart(review,state)){
 invalidateReview();
 motionFeedback('관절값 또는 연결 상태 변경 · 다시 검토하세요.');
}
updateAction();
const posture=state.manual_posture;
$('manualPosture').textContent=(posture?.message||'수동 조종 자세 확인 대기')+(Number.isFinite(posture?.tilt_deg)?' · 하향 편차 '+posture.tilt_deg.toFixed(1)+'°':'');
$('manualPosture').style.color=posture?.allowed?'#82d5b3':'#e4b079';
if(state.config.jog){$('jogSpeed').max=state.config.jog.max_speed_mm_s;}
$('jogSpeed').disabled=state.control_mode==='trial';
}catch(e){heartbeatActive=false;state.motion_enabled=false;state.connected=false;invalidateReview();notify('백엔드 통신 연결 끊김')}finally{refreshing=false}}
let recordCommandPending=false;
function updateRecording(){
 const r=state.recording||{},active=r.state==='recording',finalizing=r.state==='finalizing';
 $('recordStart').disabled=recordCommandPending||active||finalizing||!state.connected||!camerasReady();
 $('recordStop').disabled=recordCommandPending||!active;
 $('recordStatus').textContent=active?'● 녹화 중 · '+r.elapsed+'초 · 표본 '+r.samples+'개':finalizing?'보고서 생성 중':r.state==='done'?'녹화 완료 · '+r.elapsed+'초 · '+r.samples+'개 표본':r.state==='error'?'녹화 오류 · '+r.error:'녹화 대기';
 $('recordStatus').style.color=active?'#f09390':'';
 $('recordCurrent').textContent='그리퍼 전류 '+(Number.isFinite(state.gripper_current_ma)?state.gripper_current_ma.toFixed(0):'—')+' mA';
 const files=r.files||{},labels={replay:'영상·그래프 동시 재생',report:'Excel 보고서',hand_video:'핸드 MP4 영상',video:'탑뷰 MP4 영상',csv:'초당 데이터 CSV'};
 $('recordDownloads').replaceChildren(...Object.entries(files).map(([key,url])=>{const a=document.createElement('a');a.href=url;a.textContent=labels[key];if(key==='replay'){a.target='_blank';a.rel='noopener'}return a}));
}
async function recordAction(action){
 if(recordCommandPending)return;
 recordCommandPending=true;updateRecording();
 try{const r=await command('recording/'+action);if(r?.recording)state.recording=r.recording}
 finally{recordCommandPending=false;await refresh();updateRecording()}
}
$('recordStart').onclick=()=>recordAction('start');
$('recordStop').onclick=()=>recordAction('stop');
const cameraRoles=['hand','top'];
function camerasReady(){return cameraRoles.every(role=>state.cameras?.[role]?.connected)}
function updateCamera(role){
 const camera=state.cameras?.[role]||{};
 const view=$(role+'View'), placeholder=$(role+'Placeholder'), info=$(role+'Info');
 info.textContent=camera.connected
  ? camera.resolution+' · '+fmt(camera.fps)+' FPS'+(camera.target_fps?' / 목표 '+camera.target_fps+' FPS':'')+(camera.lag_ms!=null?' · 지연 '+fmt(camera.lag_ms)+' ms':'')
  : camera.error?'영상 연결 오류 · '+camera.error:camera.source?'영상 수신 대기':'영상 대기';
 placeholder.hidden=!!camera.connected;
 view.hidden=!camera.connected;
 if(camera.connected&&!view.getAttribute('src')) view.setAttribute('src','/camera/'+role+'.mjpg');
 if(!camera.connected&&view.getAttribute('src')) view.removeAttribute('src');
 if(camera.source&&Array.from($(role+'Devices').options).some(option=>option.value===camera.source)){
  // Keep an in-progress picker selection, but show a newly connected device.
  if(view.dataset.source!==camera.source) $(role+'Devices').value=camera.source;
  view.dataset.source=camera.source;
 }else delete view.dataset.source;
}
async function scan(){
 try{
  const devices=await api('devices');
  for(const role of cameraRoles){
   const select=$(role+'Devices'), previous=select.value;
   select.replaceChildren(new Option('RGB 카메라 선택',''),...devices.map(device=>new Option(device.label,device.id)));
   const source=state.cameras?.[role]?.source||previous||devices.find(device=>device.preferred_role===role)?.id;
   if(devices.some(device=>device.id===source))select.value=source;
  }
 }catch(error){notify(error.message)}
}
async function robotConnect(){
 if(bringupBusy)return;
 if(state.finite_motion_active){motionFeedback('진행 중인 목표 이동 완료 후 연결하세요.');return}
 let approved=false;
 if(state.config?.mode!=='simulation'&&(state.bringup?.state==='stopped'||$('host').value!==state.config?.host||$('ns').value!==state.config?.namespace)){
  approved=confirm('작업 반경이 안전하며 Bringup 시작 중 Servo ON 가능성을 확인했습니까?');
  if(!approved)return;
 }
 bringupBusy=true;$('robotConnect').disabled=true;setKeyboardEnabled(false);
 if(heartbeatActive||state.motion_enabled||heldJog)await releaseApproval('manual');
 notify('Bringup · ROS · MoveIt · Controller · Servo · Gripper 순차 준비 중…');
 try{await command('robot/connect',{host:$('host').value,namespace:$('ns').value,approved})}
 finally{bringupBusy=false;await refresh()}
}
async function manageBringup(operation){
 if(bringupBusy)return;
 const action=operation==='stop'?'종료':'재시작';
 const warning=operation==='stop'?'로봇이 정지 상태이며 Bringup 종료를 승인합니까?':'작업 반경이 안전하며 Bringup 재시작 중 Servo ON 가능성을 확인했습니까?';
 if(!confirm(warning))return;
 bringupBusy=true;setKeyboardEnabled(false);$('robotConnect').disabled=true;
 notify('Bringup '+action+' 중…');
 try{await command('bringup/'+operation,{host:$('host').value,namespace:$('ns').value,approved:true})}
 finally{bringupBusy=false;await refresh()}
}
$('robotConnect').onclick=robotConnect;
$('stopBringup').onclick=()=>manageBringup('stop');
$('restartBringup').onclick=()=>manageBringup('restart');
$('disconnect').onclick=()=>command('disconnect');
$('scan').onclick=scan;
$('connectCameras').onclick=()=>command('camera/defaults');
for(const role of cameraRoles){
 $(role+'Connect').onclick=()=>{
  const source=$(role+'Devices').value;
  if(source)command('camera/start',{role,source});
 };
 $(role+'Stop').onclick=()=>command('camera/stop',{role});
}

$('check').onclick=async()=>{const d=await api('diagnose');$('diagnostics').hidden=false;$('diagnostics').textContent=JSON.stringify(d,null,2);notify('진단 조회 완료 · Carrier, IP, Ping, TCP, ROS 상태 확인')};
const grip=async action=>{
 if(gripperBusy||busy||$('planOnly').checked)return;
 if(heldJog||state.jog?.active||state.finite_motion_active){motionFeedback('로봇팔을 정지한 뒤 그리퍼를 조작하세요.');return}
 if(!state.gripper_state){motionFeedback('그리퍼 실제 모델 및 상태 확인 필요');return}
 if(!executionApproved()){motionFeedback('실물 실행 승인을 먼저 확인하세요.');return}
 const input=$('gripperGap'),gap=Number(input.value);
 if(!input.value.trim()||!input.checkValidity()||!Number.isFinite(gap)||gap<0||gap>106){motionFeedback('닫힘 목표 간격을 0~106 mm로 입력하세요.');return}
 gripperBusy=true;
 motionFeedback('그리퍼 '+(action==='open'?'최대 열림':action==='close'?'닫기 · '+(gap===0?'최대 닫힘':gap+' mm'):'열기/닫기 · 닫힘 '+(gap===0?'최대':gap+' mm'))+' 명령 전송 중…');
 try{
  const r=await command('gripper/move',{action,approved:true,gap_mm:gap});
  motionFeedback(r?.message||'그리퍼 명령 실패');
 }finally{gripperBusy=false}
};

$('checkGripper').onclick=()=>{const legacy=$('legacyFlange').checked;if(legacy&&!confirm('첨부 코드의 통신 조건을 확인했습니다. legacy X1 포트를 열어 읽기 전용 상태 조회를 수행하시겠습니까?'))return;command('gripper',{device_id:$('gripperId').value===''?null:Number($('gripperId').value),legacy_open:legacy,baud_rate:Number($('gripperBaud').value)})};
$('stop').onclick=()=>{setKeyboardEnabled(false);releaseApproval('manual')};
const axes={ArrowUp:['x',1],ArrowDown:['x',-1],ArrowLeft:['y',-1],ArrowRight:['y',1],Control:['z',-1],' ':['z',1],q:['yaw',1],e:['yaw',-1]};
const jointAxes={};
for(const [i,negative] of [...'asdfgh'].entries()){
 const name='joint_'+(i+1),positive=String(i+1);
 jointAxes[positive]=[name,1];jointAxes[negative]=[name,-1];
 const cell=document.createElement('div'),label=document.createElement('strong');label.textContent='J'+(i+1);cell.append(label);
 for(const [key,sign] of [[negative,'−'],[positive,'+']]){
  const b=document.createElement('button');b.dataset.key=key;b.textContent=key.toUpperCase()+' '+sign;cell.append(b);
 }
 $('jointKeyGrid').append(cell);
}
const inputMode=()=>$('jogInputMode').value;
const inputsFor=mode=>mode==='joint'?jointAxes:axes;
$('jogInputMode').onchange=()=>{
 releaseJog();const joint=inputMode()==='joint';
 $('cartesianJogKeys').hidden=joint;$('jointJogKeys').hidden=!joint;
 $('jogInputMode').blur();
 motionFeedback(joint?'관절 모드 · 1~6 (+), A/S/D/F/G/H (−) 동시 입력':'TCP 모드 · 방향/회전 키 동시 입력');
};
async function plan(key){
 if(!axes[key]&&key!=='Enter')return;
 if(!$('armed').checked){motionFeedback('키보드 조작 활성화를 체크하세요.');return}
 if(!document.hasFocus()||document.hidden)return;
 if(!state.connected||!state.moveit){motionFeedback('로봇 및 MoveIt 연결이 필요합니다.');return}
 if(busy)return;
 if(key==='Enter'){grip('toggle');return}
 const execute=!$('planOnly').checked;
 if(execute&&!executionApproved()){
  motionFeedback('실물 이동 중지 · '+(state.disarm_reason||'실행 승인 필요')+' · 실행 승인 버튼을 누르세요.');
  return;
 }
 if(state.config.mode!=='simulation'&&state.state!==1){motionFeedback('이전 이동 완료 대기');return}
 if(execute&&state.control_mode==='trial'&&axes[key][0]==='yaw'){motionFeedback('현재 ±5 mm 직선 시험에서 Q/E 회전은 제한됩니다.');return}
 busy=true;const revision=approvalRevision;
 try{
  const r=await command('plan',{axis:axes[key][0],sign:axes[key][1],step:axes[key][0]==='yaw'?state.config.rotation_step_deg:state.control_mode==='trial'?state.config.trial.max_step_mm:state.config.normal_step_mm,execute});
  if(revision===approvalRevision)motionFeedback((execute?'실물 실행 · ':'계획 전용 · ')+(r?.message||'요청 실패'));
 }finally{busy=false}
}
const textEntry=el=>el.matches('input:not([type=checkbox]),select,textarea,[contenteditable=true]');
const speed=()=>Number($('jogSpeed').value);
$('jogSpeed').oninput=()=>{$('jogSpeedValue').textContent=speed()+' mm/s'};
$('jogSpeed').onchange=()=>$('jogSpeed').blur();
const paintHeld=keys=>document.querySelectorAll('[data-key]').forEach(el=>el.dataset.held=String(keys?.has(el.dataset.key)||false));
function directionsFor(session){
 const result={},map=inputsFor(session.mode);
 for(const key of session.keys){const [axis,sign]=map[key];result[axis]=(result[axis]||0)+sign;}
 return result;
}
async function sendJogPulse(session){
 if(heldJog!==session||!session.started||session.pulsePending)return;
 if(!executionApproved()||!document.hasFocus()||document.hidden){releaseJog();return}
 session.pulsePending=true;const revision=session.revision;
 try{
  const r=await api('jog/pulse',{token:session.token,speed:speed(),directions:directionsFor(session)});
  if(heldJog!==session)return;
  if(!r.ok){motionFeedback(r.message);releaseJog(false)}
  else motionFeedback(r.message);
 }catch(e){if(heldJog===session){releaseJog();motionFeedback('연속 조종 통신 종료')}}
 finally{session.pulsePending=false;if(heldJog===session&&session.revision!==revision)sendJogPulse(session)}
}
async function beginJog(key){
 const mode=inputMode(),map=inputsFor(mode);
 if(selectedAction!=='manual'||!map[key]||busy||gripperBusy)return;
 if(heldJog){
  if(heldJog.mode!==mode)return;
  if(!heldJog.keys.has(key)){heldJog.keys.add(key);heldJog.revision++;paintHeld(heldJog.keys);sendJogPulse(heldJog)}
  return;
 }
 if($('planOnly').checked||state.control_mode==='trial'||state.config?.mode==='simulation'){
  if(mode==='joint'){motionFeedback('관절 동시 조종에는 일반 수동 실행 승인이 필요합니다.');return}
  await plan(key);return;
 }
 if(!$('armed').checked){motionFeedback('키보드 조작 활성화를 체크하세요.');return}
 if(!executionApproved()||!document.hasFocus()||document.hidden){motionFeedback('실행 승인을 확인하세요.');return}
 if(!state.connected||!state.moveit){motionFeedback('로봇 및 MoveIt 연결 필요');return}
 if(!state.manual_posture?.allowed){motionFeedback(state.manual_posture?.message||'하향 자세 잠금');return}
 if(mode==='joint'&&!state.jog?.joint_ready){motionFeedback('MoveIt 관절 조종 입력 연결 필요');return}
 const session={mode,keys:new Set([key]),token:crypto.randomUUID(),started:false,pulsePending:false,revision:0};
 heldJog=session;paintHeld(session.keys);
 try{
  const deadline=performance.now()+1000;
  while(heldJog===session){
   const r=await api('jog/start',{token:session.token,mode,directions:directionsFor(session),speed:speed()});
   if(heldJog!==session){api('jog/stop',{token:session.token}).catch(()=>{});return}
   if(r.ok){session.started=true;await sendJogPulse(session);return}
   if(r.message!=='이전 이동 정지 대기'||performance.now()>=deadline){motionFeedback(r.message);releaseJog(false);return}
   await new Promise(resolve=>setTimeout(resolve,40));
  }
 }catch(e){if(heldJog===session){releaseJog();motionFeedback('연속 조종 시작 실패')}}
}
function releaseKey(key){
 const session=heldJog;
 if(!session?.keys.has(key))return;
 session.keys.delete(key);session.revision++;
 if(!session.keys.size){releaseJog();return}
 paintHeld(session.keys);sendJogPulse(session);
}
function releaseJog(send=true){
 const session=heldJog;
 if(!session)return;
 heldJog=null;paintHeld(null);
 if(send)api('jog/stop',{token:session.token}).then(r=>motionFeedback(r.message)).catch(()=>motionFeedback('정지 요청 · 입력 신호 중단'));
}
setInterval(()=>{if(heldJog)sendJogPulse(heldJog)},40);
document.addEventListener('keydown',e=>{
 if($('actionDialog').open||$('motionDialog').open){
  if(e.key==='Escape'){e.preventDefault();$('stop').click()}
  return;
 }
 if(e.key==='Escape'){$('stop').click();return}
 if(textEntry(e.target)||(['Enter',' '].includes(e.key)&&e.target.closest('button,summary,a')))return;
 if(e.key==='Home'&&!e.repeat){e.preventDefault();selectAction('home');return}
 if(selectedAction!=='manual')return;
 const key=e.key.length===1?e.key.toLowerCase():e.key;
 if(!inputsFor(inputMode())[key]&&key!=='Enter')return;
 e.preventDefault();
 if(e.repeat)return;
 if(key==='Enter'){if($('armed').checked)grip('toggle');return}
 beginJog(key);
});
document.addEventListener('keyup',e=>{const key=e.key.length===1?e.key.toLowerCase():e.key;if(heldJog?.keys.has(key)){e.preventDefault();releaseKey(key)}});
document.querySelectorAll('[data-key]').forEach(b=>{
 const key=b.dataset.key;
 if(key==='Enter'){b.onclick=()=>grip('toggle');return}
 b.addEventListener('pointerdown',e=>{if(e.button!==0)return;e.preventDefault();b.setPointerCapture(e.pointerId);beginJog(key)});
 for(const event of ['pointerup','pointercancel','lostpointercapture'])b.addEventListener(event,()=>releaseKey(key));
});
$('armMotion').onclick=()=>{
 if(selectedAction!=='manual'||$('planOnly').checked||state.finite_motion_active)return;
 const blockers=state.motion_blockers;if(blockers?.length){$('motionFeedback').textContent='실행 승인 불가 · '+blockers.join(' · ');return}
 $('motionDialogText').textContent=state.trial_enabled?'현재 위치 주변 승인된 5 mm 시험 영역에서 1 mm 직선 이동을 수행합니다. 회전·원점 이동은 차단됩니다. 주변 안전을 다시 확인하세요.':'일반 수동 조종은 키를 누르는 동안 설정 속도로 이동하고 키를 놓으면 정지합니다. 전체 작업 반경과 주변 장애물을 확인한 후 실행을 승인하세요.';
 $('motionDialog').showModal();
};
$('motionDismiss').onclick=()=>$('motionDialog').close();
$('motionConfirm').onclick=async()=>{
 if(armPending||selectedAction!=='manual'||$('planOnly').checked)return;
 $('motionDialog').close();armPending=true;const revision=++approvalRevision;
 try{
  const r=await command('arm',{});
  if(revision!==approvalRevision||!document.hasFocus()){
   if(r?.ok)await api('cancel',{reason:'focus_lost'});
   return;
  }
  $('motionFeedback').textContent=r?.message||'실행 승인 요청 실패';
  if(r?.ok){$('planOnly').checked=false;setKeyboardEnabled(true);state.motion_enabled=true;state.disarm_reason=null;heartbeatActive=true;await api('heartbeat',{});$('armed').blur()}
 }finally{armPending=false;updateApprovalDisplay();await refresh()}
};
async function releaseApproval(reason){
 invalidateReview();
 $('motionDialog').close();
 releaseJog();
 ++approvalRevision;heartbeatActive=false;state.motion_enabled=false;state.disarm_reason='사용자 실행 취소';updateApprovalDisplay();
 const r=await command('cancel',{reason});
 $('motionFeedback').textContent=r?.message||'실행 승인 해제 요청 실패';
 await refresh();
}
$('armed').onchange=()=>{setKeyboardEnabled($('armed').checked);$('armed').blur();if(!$('armed').checked&&(heartbeatActive||state.motion_enabled||armPending))releaseApproval('manual')};
$('disarmMotion').onclick=()=>releaseApproval('manual');
// The picker selects a workflow. Never widen the controller's workspace or switch
// the physical controller out of a restricted mode when changing a browser tab.
$('controlMode').onchange=()=>{
 selectAction($('controlMode').value==='moveit'?'joint':'manual');
 $('controlMode').value=isMoveItAction()?'moveit':'normal';
 $('controlMode').blur();
};
$('planOnly').onchange=()=>{invalidateReview();if($('planOnly').checked&&(heartbeatActive||state.motion_enabled||armPending))releaseApproval('manual');updateApprovalDisplay();$('planOnly').blur()};
setInterval(()=>{if(heartbeatActive&&document.hasFocus()&&!document.hidden)api('heartbeat',{}).catch(()=>{})},300);
function onFocusLost(){
 // A reviewed MoveIt target may be inspected again. Never resume a pending
 // confirmation or dispatch a new request while the window is inactive.
 if(isMoveItAction()&&review&&!actionPending){
  $('actionDialog').close();
  motionFeedback('목표 유지 · 복귀 후 시작 자세를 다시 확인합니다.');
 }else invalidateReview();
 $('motionDialog').close();
 releaseJog();
 if(!heartbeatActive&&!state.motion_enabled&&!armPending&&!busy)return;
 ++approvalRevision;heartbeatActive=false;state.motion_enabled=false;state.disarm_reason='브라우저 포커스 상실';updateApprovalDisplay();
 api('cancel',{reason:'focus_lost'}).then(response=>{
  if(response.finite_motion_active){state.finite_motion_active=true;motionFeedback('접수한 목표 이동 계속 · 다음 목표는 별도 실행');updateApprovalDisplay()}
  else motionFeedback(isMoveItAction()?'접수된 이동 없음 · 새 실행은 목표를 확인하세요.':'키보드 조종 정지 · 웹으로 돌아와 실행 승인 필요');
 }).catch(()=>{});
 motionFeedback('브라우저 포커스 상실 · 신규 조종 승인 해제');
}
window.addEventListener('blur',onFocusLost);
window.addEventListener('focus',()=>{
 if(isMoveItAction()&&review)refresh();
});
document.addEventListener('visibilitychange',()=>{if(document.hidden)onFocusLost()});
// Only a reviewed target is retained. Approval is never saved or replayed.
let selectedAction='manual',review=null,actionRevision=0,actionPending=false;
const actionButtons=[...$('actionList').querySelectorAll('button')];
const actionName=()=>actionButtons.find(b=>b.dataset.action===selectedAction).textContent;
const isMoveItAction=()=>['joint','home'].includes(selectedAction);
const isGrip=()=>['open','close'].includes(selectedAction);
const currentJoints=robot=>jointRows.map((_,i)=>robot.joints?.['joint_'+(i+1)]);
function invalidateReview(){
 ++actionRevision;
 review=null;
 $('actionDialog').close();
 updateAction();
}
function selectAction(action){
 if(actionPending||heldJog||armPending||busy||gripperBusy||state.finite_motion_active||action===selectedAction)return;
 selectedAction=action;
 $('controlMode').value=isMoveItAction()?'moveit':'normal';
 $('moveitHint').hidden=!isMoveItAction();
 $('disarmMotion').hidden=isMoveItAction();
 if(isMoveItAction()){setKeyboardEnabled(false);$('motionDialog').close()}
 for(const button of actionButtons)button.setAttribute('aria-pressed',String(button.dataset.action===action));
 for(const panel of document.querySelectorAll('[data-panel]'))panel.hidden=!panel.dataset.panel.split(' ').includes(action);
 $('actionBar').hidden=action==='manual';
 $('jogSpeed').parentElement.hidden=isGrip();
 $('armMotion').hidden=action!=='manual';
 $('manualPosture').hidden=action!=='manual';
 $('armed').parentElement.hidden=action!=='manual';
 if(action!=='manual'&&heartbeatActive)releaseApproval('manual');
 invalidateReview();updateApprovalDisplay();
 motionFeedback(actionName()+' 선택 · '+(action==='manual'?'키보드 및 화면 조종':'설정 확인 대기'));
}
function updateAction(){
 const manual=selectedAction==='manual',only=$('planOnly').checked;
 const button=$('actionRun');
 $('homeAngles').textContent=state.config?.home_joint_degrees?.map((n,i)=>'J'+(i+1)+' '+n+'°').join(' · ')||'Home 설정 수신 대기';
 button.disabled=actionPending||!state.connected||busy||gripperBusy||armPending||!!state.finite_motion_active;
 for(const b of actionButtons)b.disabled=actionPending||!!state.finite_motion_active||!!heldJog;

 $('controlMode').disabled=busy||armPending||!!heldJog||actionPending||!!state.finite_motion_active;
 if(manual)return;
 const checked=review!==null;
 button.textContent=actionPending?'처리 중…':checked&&!only?actionName()+' 실행 확인':isGrip()?'설정 검토':'MoveIt 계획 확인';
 $('actionSummary').textContent=checked?review.summary:isGrip()?'설정 검토 시 그리퍼는 움직이지 않습니다.':'현재 자세에서 경로를 계산합니다. 실물 이동 없음';
 if(only&&isGrip()){button.disabled=true;$('actionSummary').textContent='계획 전용 · 그리퍼 개폐 불가'}
 if(checked&&only)button.textContent='다시 계획 확인';
 if(checked&&!only&&state.motion_enabled){
  button.disabled=true;
  $('actionSummary').textContent+=' · 기존 승인 해제 대기';
 }
 if(checked&&!only&&state.motion_blockers?.length){
  button.disabled=true;
  $('actionSummary').textContent+=' · '+state.motion_blockers.join(' · ');
 }
 if(checked&&!only&&isMoveItAction()&&!state.moveit){
  button.disabled=true;$('actionSummary').textContent+=' · MoveIt 연결 대기';
 }
 if(checked&&!only&&isMoveItAction()&&state.control_mode!=='normal'){
  button.disabled=true;$('actionSummary').textContent+=' · 컨트롤러 제한 모드에서 실행 불가';
 }
}
function actionTarget(){
 const body={speed_mm_s:speed()};
 if(isGrip()){
  const gap=$('gripperGap');
  if(selectedAction==='close'&&(!gap.value.trim()||!gap.checkValidity()))throw Error('닫힘 간격을 0~106 mm 범위에서 입력하세요.');
  return {path:'gripper/move',body:{action:selectedAction,gap_mm:selectedAction==='open'?0:Number(gap.value)}};
 }
 if(selectedAction==='home')return {path:'home',body};
 const scope=$('jointScope').value;
 const rows=scope==='all'?jointRows:[jointRows[Number(scope)-1]];
 if(rows.some(row=>!row.input.checkValidity()||!row.input.value.trim()))throw Error('목표 관절 각도와 허용 범위를 확인하세요.');
 if(scope==='all')body.angles_deg=rows.map(row=>Number(row.input.value));
 else body.joint_targets={[scope]:Number(rows[0].input.value)};
 return {path:'joint/move',body};
}
function matchesStart(plan,robot){
 return robot.connected&&robot.ros_joint_fresh&&!robot.finite_motion_active&&!robot.jog?.active&&
  plan.mode===robot.control_mode&&plan.environment===robot.config?.mode&&
  currentJoints(robot).every((v,i)=>Number.isFinite(v)&&Math.abs(v-plan.start[i])<=0.003)&&
  (!isGrip()||!robot.gripper_error&&!robot.gripper_checking&&!robot.gripper_state?.partial&&robot.gripper_state?.device_id===plan.device&&robot.gripper_state?.present_position===plan.position);
}
async function reviewAction(){
 const revision=++actionRevision;
 review=null;actionPending=true;updateAction();
 try{
  const target=actionTarget();
  const start=currentJoints(state);
  if(!start.every(Number.isFinite)||!state.ros_joint_fresh)throw Error('최신 관절값 수신 필요');
  const plan={...target,start,mode:state.control_mode,environment:state.config.mode,device:state.gripper_state?.device_id,position:state.gripper_state?.present_position};
  if(isGrip()){
   if(!Number.isInteger(state.gripper_state?.device_id)||!Number.isFinite(state.gripper_state.present_position)||state.gripper_state.partial||state.gripper_error||state.gripper_checking)throw Error('그리퍼 응답을 먼저 확인하세요.');
   plan.summary=selectedAction==='open'?'최대 열림':target.body.gap_mm===0?'0 mm · 최대 닫힘':'닫힘 목표 '+target.body.gap_mm+' mm';
  }else{
   motionFeedback(actionName()+' · MoveIt 경로 계산 중');
   const r=await api(target.path,{...target.body,execute:false});
   if(revision!==actionRevision)return;
   if(!r.ok||r.targets_deg?.length!==6||!r.targets_deg.every(Number.isFinite))throw Error(r.message||'계획 실패');
   plan.summary=r.targets_deg.map((v,i)=>'J'+(i+1)+' '+v.toFixed(2)+'°').join(' · ')+' / '+speed()+' mm/s';
  }
  if(revision!==actionRevision)return;
  review=plan;
  motionFeedback(actionName()+(isGrip()?' 설정 검토 완료':' 계획 확인 완료')+' · 실물 이동 없음');
 }catch(e){if(revision===actionRevision)motionFeedback(e.message)}
 finally{actionPending=false;updateAction()}
}
$('actionRun').onclick=()=>{
 if(actionPending||selectedAction==='manual'||$('actionRun').disabled)return;
 if(!review||$('planOnly').checked)return reviewAction();
 if(!matchesStart(review,state)){invalidateReview();motionFeedback('시작 상태 변경 · 다시 검토하세요.');return}
 $('actionTitle').textContent=actionName()+' · '+(state.config.mode==='simulation'?'모의':'실물')+' 1회 실행';
 $('actionText').textContent=review.summary+'\n'+(isGrip()?'핑거 사이와 주변을 확인하세요.':'실행 시 다시 계획합니다. 전체 작업 반경을 확인하세요. 서버 접수 후 창을 벗어나도 목표 이동이 계속됩니다.');
 $('actionConfirm').textContent=isMoveItAction()?'MoveIt · '+actionName()+' 1회 실행':actionName()+' 1회 승인·실행';
 $('actionDialog').showModal();
 $('actionBack').focus();
};
$('actionBack').onclick=()=>$('actionDialog').close();
$('actionConfirm').onclick=async()=>{
 if(!$('actionDialog').open||!review||actionPending||$('planOnly').checked||document.hidden||!document.hasFocus())return;
 const plan=review,revision=++actionRevision;
 const valid=()=>revision===actionRevision&&document.hasFocus()&&!document.hidden&&!$('planOnly').checked;
 $('actionDialog').close();review=null;actionPending=true;busy=true;armPending=true;updateAction();updateApprovalDisplay();
 let armedHere=false;
 try{
  const latest=await api('status');
  if(!valid()||!matchesStart(plan,latest)||JSON.stringify(actionTarget().body)!==JSON.stringify(plan.body))throw Error('상태 또는 목표 변경 · 재검토 필요');
  if(isMoveItAction()&&(latest.control_mode!=='normal'||!latest.moveit))throw Error('MoveIt 연결 및 컨트롤러 모드 확인 필요');
  if(latest.motion_enabled||heartbeatActive)throw Error('기존 수동 승인을 해제한 후 다시 검토하세요.');
  if(latest.motion_blockers?.length)throw Error(latest.motion_blockers.join(' · '));
  armedHere=true;
  const result=await api('arm',{});
  if(!result.ok){armedHere=false;throw Error(result.message||'승인 실패')}
  if(!valid())return;
  heartbeatActive=true;state.motion_enabled=true;
  motionFeedback(actionName()+' · 1회 실행 중');
  const body=isGrip()?{...plan.body,approved:true}:{...plan.body,execute:true};
  const response=await api(plan.path,body);
  if(valid()||(isMoveItAction()&&state.disarm_reason==='브라우저 포커스 상실'))motionFeedback(response.message||'명령 응답 확인 필요');
 }catch(e){if(valid())motionFeedback(e.message)}
 finally{
  if(armedHere){
   ++approvalRevision;heartbeatActive=false;state.motion_enabled=false;
   try{
    const cancelled=await api('cancel',{reason:valid()?'manual':'focus_lost'});
    if(!cancelled.ok)motionFeedback('승인 해제 응답 확인 필요');
   }
   catch{motionFeedback('승인 해제 통신 실패 · 장치 상태 확인 필요')}
  }
  armPending=false;busy=false;actionPending=false;updateAction();await refresh();
 }
};
for(const b of actionButtons)b.onclick=()=>selectAction(b.dataset.action);
$('jointScope').onchange=()=>{
 jointRows.forEach(({input},i)=>input.disabled=$('jointScope').value!=='all'&&Number($('jointScope').value)!==i+1);
 invalidateReview();
};
for(const field of [$('gripperGap'),$('jogSpeed'),...jointRows.map(r=>r.input)])field.addEventListener('input',invalidateReview);
setInterval(refresh,500);refresh();scan();
