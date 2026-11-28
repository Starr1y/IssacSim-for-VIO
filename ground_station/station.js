const byId = id => document.getElementById(id);
const svgNS = 'http://www.w3.org/2000/svg';
const modes = {LANDED:'已着陆', TAKEOFF:'起飞', HOVER:'悬停', RETURN_CLIMB:'返航爬升', ALIGN:'对准平台', DESCEND:'下降', HOLD:'定点悬停', GOTO:'飞往航点', MANUAL:'键盘控制', VELOCITY:'手动控制'};
const actions = {mission:'一键起降', takeoff:'起飞', land:'返航降落', return_land:'返航降落', hold:'刹停悬停', goto:'飞往目标点', route:'执行路径', imu_noise:'IMU 噪声', wind:'风扰动', play:'继续播放', pause:'暂停', stop:'结束并保存',vio_zero:'OpenVINS 归零',restart:'重新开始仿真',pid_apply:'应用 PID',pid_reset:'恢复 PID'};
const colors = {ink:'#514a40', grid:'#e1dbce', paper:'#fdfbf7', actual:'#ad402e', planned:'#8d8271', estimate:'#326962', fused:'#31578d'};
const exampleRoute = '0,0,6\n3,0,6\n3,3,6\n0,3,6\n0,0,6';
const exampleHighRoute = '0,0,120\n140,0,120\n140,100,120\n0,100,120\n0,0,120';
let flightLimits = {bounds_m:[[-260,260],[-200,200],[.65,220]],min_waypoint_z_m:1.15};
let windDirty = false;
let activeDirection = null;
let velocityTimer;
let toastTimer;
let noiseDirty = false;
let lastLog = '';
let chartData;
let heightMode='absolute';
let heightPointer=null;
const pidFields=['position_kp','velocity_kp','velocity_ki','velocity_kd'];
let pidDirty=false;
let pidBusy=false;
let pidRecommendation=null;
let pidSession=null;
let lastZero=null;

for (const button of document.querySelectorAll('[data-icon]')) {
  const svg = document.createElementNS(svgNS,'svg');
  svg.setAttribute('class','icon');
  svg.setAttribute('aria-hidden','true');
  const use = document.createElementNS(svgNS,'use');
  use.setAttribute('href','#i-'+button.dataset.icon);
  svg.append(use);
  button.prepend(svg);
}
for (const button of document.querySelectorAll('.control')) button.disabled = true;
byId('windEnabled').disabled = true;

function number(id) {
  const field = byId(id);
  if (!field.reportValidity() || !Number.isFinite(field.valueAsNumber)) {
    throw Error('请填写有效数值');
  }
  return field.valueAsNumber;
}

function toast(message) {
  const element = byId('toast');
  element.textContent = message;
  element.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { element.hidden = true; },3500);
}

async function send(action, data = {}) {
  try {
    const response = await fetch('/api/command', {
      method:'POST',
      headers:{'Content-Type':'application/json'},
      body:JSON.stringify({action,data})
    });
    const result = await response.json();
    if (!response.ok) throw Error(result.error);
    if (action === 'vio_zero') byId('vioZero').disabled=true;
    if (action === 'restart') byId('restartSimulation').disabled=true;
    if (action !== 'velocity') toast('已发送 · '+actions[action]);
    return true;
  } catch (error) {
    toast(error.message);
    return false;
  }
}

function stopVelocity(sendHold = true) {
  if (!activeDirection) return;
  activeDirection.classList.remove('active');
  activeDirection = null;
  clearInterval(velocityTimer);
  if (sendHold) send('hold');
}

for (const button of document.querySelectorAll('[data-command]')) {
  button.addEventListener('click', () => {
    try {
      const action = button.dataset.command;
      stopVelocity(false);
      const data = action === 'mission' || action === 'takeoff' ? {height_m:number('height')} : {};
      send(action,data);
    } catch (error) { toast(error.message); }
  });
}

for (const button of document.querySelectorAll('[data-v],[data-y]')) {
  function startVelocity() {
    if (button.disabled || activeDirection === button) return;
    stopVelocity(false);
    activeDirection = button;
    button.classList.add('active');
    const data = {
      velocity_m_s:button.dataset.v ? button.dataset.v.split(',').map(Number) : [0,0,0],
      yaw_rate_deg_s:Number(button.dataset.y || 0)
    };
    send('velocity',data);
    velocityTimer = setInterval(() => send('velocity',data),200);
  }
  button.addEventListener('pointerdown', event => {
    if (event.button !== 0) return;
    event.preventDefault();
    button.focus({preventScroll:true});
    button.setPointerCapture(event.pointerId);
    startVelocity();
  });
  button.addEventListener('keydown', event => {
    if (![' ','Enter'].includes(event.key)) return;
    event.preventDefault();
    startVelocity();
  });
  button.addEventListener('keyup', event => {
    if ([' ','Enter'].includes(event.key) && activeDirection === button) stopVelocity();
  });
  for (const name of ['pointerup','pointercancel','lostpointercapture','blur']) {
    button.addEventListener(name, () => { if (activeDirection === button) stopVelocity(); });
  }
}
window.addEventListener('blur', () => stopVelocity());
document.addEventListener('visibilitychange', () => { if (document.hidden) stopVelocity(); });

function parseRoute(text) {
  const trimmed = text.trim();
  let points;
  if (trimmed.startsWith('[')) {
    try { points = JSON.parse(trimmed); }
    catch { throw Error('航点 JSON 格式有误'); }
  } else {
    points = trimmed.split(/\r?\n/).map((line,index) => {
      const value = line.trim();
      if (!value || value.startsWith('#')) return null;
      const fields = value.split(/(?:\s*[,，;]\s*|\s+)/);
      if (fields.length !== 3 || fields.some(field => !field)) throw Error('第 '+(index+1)+' 行需要 X、Y、Z');
      return fields.map(Number);
    }).filter(Boolean);
  }
  if (!Array.isArray(points) || points.length < 1 || points.length > 64) throw Error('请输入 1–64 个航点');
  points.forEach((point,index) => {
    if (!Array.isArray(point) || point.length !== 3 || !point.every(Number.isFinite)) throw Error('航点 '+(index+1)+' 格式有误');
    if (point.some((n,axis)=>n<flightLimits.bounds_m[axis][0] || n>flightLimits.bounds_m[axis][1]) || point[2]<flightLimits.min_waypoint_z_m) {
      throw Error('航点 '+(index+1)+' 超出飞行范围');
    }
  });
  return points;
}

byId('exampleRoute').addEventListener('click', () => { byId('routeInput').value = exampleRoute; });
byId('exampleHighRoute').addEventListener('click', () => { byId('routeInput').value = exampleHighRoute; });
byId('routeForm').addEventListener('submit', event => {
  event.preventDefault();
  try {
    send('route',{waypoints_m:parseRoute(byId('routeInput').value),dwell_s:number('dwell'),return_land:byId('routeLand').checked});
  } catch (error) { toast(error.message); }
});
byId('targetForm').addEventListener('submit', event => {
  event.preventDefault();
  try { send('goto',{position_m:['x','y','z'].map(number)}); }
  catch (error) { toast(error.message); }
});
for (const id of ['noiseEnabled','noiseScale']) byId(id).addEventListener('input', () => { noiseDirty = true; });
byId('noiseForm').addEventListener('submit', async event => {
  event.preventDefault();
  try {
    if (await send('imu_noise',{enabled:byId('noiseEnabled').checked,scale:number('noiseScale')})) noiseDirty = false;
  } catch (error) { toast(error.message); }
});

async function applyWind() {
  try {
    const enabled=byId('windEnabled').checked;
    const data=enabled ? {enabled,strength:number('windStrength'),bearing_deg:number('windBearing')} : {enabled};
    windDirty=true;
    await send('wind',data);
  } catch (error) { toast(error.message); }
  finally { windDirty=false; }
}
for (const id of ['windStrength','windBearing']) byId(id).addEventListener('input',()=>{windDirty=true;});
byId('windEnabled').addEventListener('change',()=>applyWind());
byId('windForm').addEventListener('submit',event=>{event.preventDefault();applyWind();});

function setPidFields(gains) {
  for (const key of pidFields) byId(key).value=gains[key];
}
for (const key of pidFields) byId(key).addEventListener('input',()=>{pidDirty=true;});
byId('pidForm').addEventListener('submit',async event=>{
  event.preventDefault();
  try {
    const gains=Object.fromEntries(pidFields.map(key=>[key,number(key)]));
    if (await send('pid_apply',{gains})) pidDirty=false;
  } catch(error) { toast(error.message); }
});
byId('pidReset').addEventListener('click',async()=>{
  if (await send('pid_reset')) pidDirty=false;
});
byId('pidFill').addEventListener('click',async()=>{
  if (pidRecommendation && await send('pid_apply',{gains:pidRecommendation})) pidDirty=false;
});

async function runPidTrial(method,settings) {
  if (pidBusy) return;
  pidBusy=true;
  const session=pidSession;
  byId('pidLocal').disabled=true;
  byId('pidApi').disabled=true;
  byId('pidFill').hidden=true;
  const display=byId('pidTrial');
  display.hidden=false;
  display.textContent=method==='api'?'等待模型候选并试跑…':'正在试跑候选…';
  try {
    const response=await fetch('/api/pid/tune',{
      method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(settings?{method,settings}:{method})
    });
    const result=await response.json();
    if (session!==pidSession) return;
    if (!response.ok) throw Error(result.error);
    pidRecommendation=result.gains;
    if (!result.after) {
      display.textContent='试跑 '+result.evaluated+' 组，暂未找到更好的参数';
      return;
    }
    const before=result.before,after=result.after;
    display.textContent='越低越好 · 原值 → 推荐值\n试飞 '+before.elapsed_s+' → '+after.elapsed_s+' s\n跟踪误差积分 '+before.tracking_error_m_s+' → '+after.tracking_error_m_s+' m·s\n高度超调 '+before.vertical_overshoot_m+' → '+after.vertical_overshoot_m+' m\n落点偏差 '+before.landing_error_m+' → '+after.landing_error_m+' m';
    byId('pidFill').hidden=false;
  } catch(error) { if(session===pidSession)display.textContent=error.message; }
  finally { pidBusy=false; }
}
byId('pidLocal').addEventListener('click',()=>runPidTrial('local'));
const pidDialog=byId('pidApiDialog');
byId('pidApi').addEventListener('click',async()=>{
  byId('pidApiStored').hidden=true;
  pidDialog.showModal();
  try {
    const response=await fetch('/api/pid/settings');
    if (!response.ok || !pidDialog.open) return;
    const defaults=await response.json();
    for (const [id,key] of [['pidApiUrl','base_url'],['pidApiModel','model']]) {
      if (!byId(id).value) byId(id).value=defaults[key];
    }
    byId('pidApiStored').hidden=!defaults.configured;
  } catch { /* The manual form can still submit a new configuration. */ }
});
byId('pidApiClose').addEventListener('click',()=>pidDialog.close());
pidDialog.addEventListener('close',()=>{byId('pidApiKey').value='';});
byId('pidApiStored').addEventListener('click',()=>{
  pidDialog.close();
  runPidTrial('api');
});
byId('pidApiForm').addEventListener('submit',event=>{
  event.preventDefault();
  const settings={base_url:byId('pidApiUrl').value,model:byId('pidApiModel').value,api_key:byId('pidApiKey').value};
  byId('pidApiKey').value='';
  pidDialog.close();
  runPidTrial('api',settings);
});

function canvas(id) {
  const element = byId(id);
  const w = element.clientWidth;
  const h = element.clientHeight;
  const dpr = Math.min(window.devicePixelRatio || 1,2);
  element.width = w*dpr;
  element.height = h*dpr;
  const g = element.getContext('2d');
  g.scale(dpr,dpr);
  g.font = '12px Consolas, monospace';
  g.lineJoin = 'round';
  g.lineCap = 'round';
  return {g,w,h};
}

const chartResize = new ResizeObserver(() => {
  if (!chartData) return;
  drawMap(chartData.telemetry);
  drawHeight(chartData.actual,chartData.vio,chartData.fused);
});
chartResize.observe(byId('map'));
chartResize.observe(byId('heightChart'));

function trace(g, points, x, y, color, dash = [], width = 2, maxGap = Infinity) {
  g.strokeStyle = color;
  g.lineWidth = width;
  g.setLineDash(dash);
  g.beginPath();
  points.forEach((p,i) => {
    if (i && p[0]-points[i-1][0]<=maxGap) g.lineTo(x(p[0]),y(p[1]));
    else g.moveTo(x(p[0]),y(p[1]));
  });
  g.stroke();
  g.setLineDash([]);
}

function drawMap(telemetry) {
  const {g,w,h} = canvas('map');
  const track = telemetry.track || [];
  const route = telemetry.route?.waypoints_m || [];
  const position = telemetry.position_m;
  const target = telemetry.target_m;
  const points = [[0,0],...track,...route,...[position,target].filter(Boolean)];
  const span = [0,1].map(axis => Math.max(5,...points.map(p => Math.abs(p[axis])+1.5)));
  const scale = Math.min((w-64)/(2*span[0]),(h-64)/(2*span[1]));
  if (scale<=0) return;
  const x = value => w/2+value*scale;
  const y = value => h/2-value*scale;
  const step = [1,2,5,10,20,50,100].find(n => n*scale>=32) || 100;
  g.strokeStyle = colors.grid;
  g.lineWidth = 1;
  g.beginPath();
  for (let i = Math.ceil(-w/(2*scale*step)); x(i*step)<w; i++) {
    g.moveTo(x(i*step),0); g.lineTo(x(i*step),h);
  }
  for (let i = Math.floor(h/(2*scale*step)); y(i*step)<h; i--) {
    g.moveTo(0,y(i*step)); g.lineTo(w,y(i*step));
  }
  g.stroke();
  g.fillStyle = colors.ink;
  g.fillText('+X',w-32,h/2-8);
  g.fillText('+Y',w/2+8,16);
  g.strokeStyle = colors.ink;
  g.beginPath(); g.moveTo(16,h-16); g.lineTo(16+step*scale,h-16); g.stroke();
  g.fillText(step+' m',16,h-22);
  trace(g,route,x,y,colors.planned,[5,5],1.5);
  trace(g,track,x,y,colors.actual,[],2.5);
  g.strokeStyle = colors.ink;
  g.strokeRect(x(0)-7,y(0)-7,14,14);
  const markers = new Map();
  route.forEach(([px,py],index) => {
    const key=px+','+py;
    if (!markers.has(key)) markers.set(key,{px,py,indices:[]});
    markers.get(key).indices.push(index+1);
  });
  markers.forEach(({px,py,indices}) => {
    const label=indices.length>2 ? indices[0]+'…'+indices.at(-1) : indices.join('·');
    const width=Math.max(18,label.length*7+6);
    g.fillStyle = colors.paper;
    g.beginPath(); g.roundRect(x(px)-width/2,y(py)-9,width,18,8); g.fill();
    g.fillStyle = colors.ink;
    g.textAlign = 'center';
    g.fillText(label,x(px),y(py)+4);
  });
  g.textAlign = 'left';
  if (target) {
    const cx=x(target[0]), cy=y(target[1]);
    g.strokeStyle = colors.ink;
    g.beginPath(); g.moveTo(cx,cy-8); g.lineTo(cx+8,cy); g.lineTo(cx,cy+8); g.lineTo(cx-8,cy); g.closePath(); g.stroke();
  }
  if (position) {
    g.fillStyle = colors.actual;
    g.beginPath(); g.arc(x(position[0]),y(position[1]),4,0,Math.PI*2); g.fill();
  }
}

function drawHeight(actual, vio, fused) {
  const {g,w,h} = canvas('heightChart');
  const left=48, right=w-16, top=16, bottom=h-28;
  const end=Math.max(5,actual.at(-1)?.[0] || 0,vio.at(-1)?.[0] || 0,fused.at(-1)?.[0] || 0);
  const start=byId('heightWindow').value==='30'?Math.max(0,end-30):0;
  const errors=heightMode==='error';
  const differences=series=>series.flatMap(([t,z])=>{
    const truth=heightAt(actual,t);
    return truth===null?[]:[[t,z-truth]];
  });
  const lines=errors ? [
    [differences(vio),colors.estimate,[]],[differences(fused),colors.fused,[5,3]]
  ] : [
    [actual.map(([t,,z])=>[t,z]),colors.planned,[2,4]],[actual,colors.actual,[]],
    [vio,colors.estimate,[]],[fused,colors.fused,[5,3]]
  ];
  const bounds=lines.flatMap(([line])=>line.filter(([t])=>t>=start).map(([,z])=>z));
  const limit=errors?Math.max(.1,Math.ceil(Math.max(0,...bounds.map(Math.abs))*10)/10):Math.max(2,Math.ceil(Math.max(0,...bounds)/2)*2);
  const min=errors?-limit:Math.min(0,Math.floor(Math.min(0,...bounds)/2)*2);
  const x = t => left+(t-start)/(end-start)*(right-left);
  const y = z => bottom-(z-min)/(limit-min)*(bottom-top);
  g.strokeStyle=colors.grid;
  g.fillStyle=colors.ink;
  g.beginPath();
  for (let i=0; i<=4; i++) {
    const value=min+(limit-min)*i/4;
    g.moveTo(left,y(value)); g.lineTo(right,y(value));
    g.fillText(Number(value.toFixed(1))+' m',6,y(value)+4);
    const t=start+(end-start)*i/4;
    g.moveTo(x(t),top); g.lineTo(x(t),bottom);
    g.textAlign=i===4?'right':'left';
    g.fillText(Number(t.toFixed(1))+' s',x(t),h-9);
    g.textAlign='left';
  }
  g.stroke();
  g.save();
  g.beginPath();g.rect(left,top,right-left,bottom-top);g.clip();
  if(errors)trace(g,[[start,0],[end,0]],x,y,colors.planned,[3,3],1);
  for (const [line,color,dash] of lines) trace(g,line,x,y,color,dash,2,1);
  if(heightPointer!==null){
    const fraction=Math.max(0,Math.min(1,(heightPointer-left)/(right-left)));
    const t=start+fraction*(end-start);
    trace(g,[[t,min],[t,limit]],x,y,colors.planned,[3,3],1);
    updateHeightReadouts(t,actual,vio,fused);
  } else {
    const times=[actual,vio,fused].filter(line=>line.length).map(line=>line.at(-1)[0]);
    updateHeightReadouts(times.length?Math.min(...times):null,actual,vio,fused);
  }
  g.restore();
}

function heightAt(series,time){
  if (!series.length || time<series[0][0] || time>series.at(-1)[0]) return null;
  let left=0,right=series.length-1;
  while(left<right){
    const middle=Math.floor((left+right)/2);
    if(series[middle][0]<time)left=middle+1;else right=middle;
  }
  const [t1,z1]=series[left];
  if(t1===time)return z1;
  const [t0,z0]=series[left-1];
  return t1-t0<=1?z0+(z1-z0)*(time-t0)/(t1-t0):null;
}

function updateHeightReadouts(t,actual,vio,fused){
  const samples=[actual,vio,fused].map(line=>t===null?null:heightAt(line,t));
  const format=z=>z===null?'—':z.toFixed(2)+' m';
  ['actualHeight','vioHeight','fusedHeight'].forEach((id,i)=>{byId(id).textContent=format(samples[i]);});
  for(const [id,i] of [['vioError',1],['fusedError',2]]){
    const delta=samples[0]===null || samples[i]===null?null:samples[i]-samples[0];
    byId(id).textContent=delta===null?'':(delta>=0?'+':'−')+Math.abs(delta).toFixed(2)+' m';
  }
  byId('heightCursor').textContent=t===null?'':t.toFixed(2)+' s';
}

function redrawHeight(){
  if(chartData)drawHeight(chartData.actual,chartData.vio,chartData.fused);
}
for(const [id,mode] of [['heightAbsolute','absolute'],['heightError','error']]){
  byId(id).addEventListener('click',()=>{
    heightMode=mode;
    byId('heightPanel').dataset.mode=mode;
    byId('heightTitle').textContent=mode==='error'?'高度误差（估计 − 真值）':'高度随时间';
    byId('heightAbsolute').setAttribute('aria-pressed',String(mode==='absolute'));
    byId('heightError').setAttribute('aria-pressed',String(mode==='error'));
    redrawHeight();
  });
}
byId('heightWindow').addEventListener('change',redrawHeight);
byId('heightChart').addEventListener('pointermove',event=>{heightPointer=event.offsetX;redrawHeight();});
byId('heightChart').addEventListener('pointerleave',()=>{heightPointer=null;redrawHeight();});

function updateLog(events) {
  const key=JSON.stringify(events);
  if (key===lastLog) return;
  lastLog=key;
  byId('log').replaceChildren(...events.slice().reverse().map(event => {
    const row=document.createElement('div');
    const mode=modes[event.message.match(/([A-Z_]+)$/)?.[1]];
    const receipt=mode ? event.message.replace(/[A-Z_]+$/,mode) : event.message;
    row.classList.toggle('rejected',!event.ok);
    row.textContent=[actions[event.action] || event.action,receipt].join(' · ');
    return row;
  }));
}

function updateStation(data) {
  const t = data.telemetry || {};
  const ready = data.connected && t.lifecycle === 'ready' && !data.restarting;
  const complete = t.lifecycle === 'complete';
  const error = t.lifecycle === 'failed' || Boolean(t.receiver?.error);
  const connection = byId('connection');
  connection.dataset.state = error ? 'error' : ready && t.playing ? 'running' : 'idle';
  connection.textContent = data.restarting ? '正在保存并重启' : ready ? (t.playing?'运行中':'已暂停') : complete ? '已结束' : error ? '异常' : data.launcher?.message || '未连接';
  for (const button of document.querySelectorAll('.control')) button.disabled = !ready;
  const zeroPending=data.zero_requested && data.display_zero?.id!==data.zero_requested;
  byId('vioZero').disabled=!data.zero_available || Boolean(zeroPending);
  byId('restartSimulation').disabled=!data.restart_available;
  if (data.display_zero?.id && data.display_zero.id!==lastZero) {
    lastZero=data.display_zero.id;
    toast('已归零 · OpenVINS 与同一时刻的真值位置对齐');
  }
  if (pidSession!==data.session) {
    pidSession=data.session;
    pidDirty=false;
    pidRecommendation=null;
    byId('pidTrial').hidden=true;
    byId('pidFill').hidden=true;
  }
  const pid=t.pid;
  const editable=ready && Boolean(pid?.editable);
  byId('pidAvailability').textContent=!ready || !pid ? '等待连接' : editable ? '可应用' : '着陆后应用';
  byId('pidApply').disabled=byId('pidReset').disabled=!editable;
  byId('pidFill').disabled=!editable || pidBusy;
  byId('pidApi').disabled=byId('pidLocal').disabled=!ready || !pid || pidBusy;
  if (pid) {
    for (const key of pidFields) {
      [byId(key).min,byId(key).max]=pid.bounds[key];
    }
    if (!pidDirty)setPidFields(pid.gains);
  }
  byId('noiseEnabled').disabled = !ready;
  byId('windEnabled').disabled = !ready || !t.wind;
  if (t.flight_limits) {
    flightLimits=t.flight_limits;
    for (const id of ['height','z']) {
      byId(id).min=flightLimits.min_waypoint_z_m;
      byId(id).max=flightLimits.bounds_m[2][1];
    }
  }
  if (t.wind) {
    byId('windStrength').max=t.wind.max_strength ?? 2;
    const acceleration=Math.hypot(...(t.wind_m_s2 || []));
    byId('windStatus').textContent=t.wind.enabled ? t.wind.strength+'× · '+acceleration.toFixed(2)+' m/s²' : '已关闭';
    if (!windDirty) {
      byId('windEnabled').checked=t.wind.enabled;
      byId('windBearing').value=t.wind.bearing_deg;
      byId('windStrength').value=t.wind.strength;
    }
  }
  if (!ready) stopVelocity(false);

  const counts=t.receiver?.counts || {};
  const vio=Array.isArray(data.vio_height) ? data.vio_height : [];
  const fusion=data.fused_height || {};
  const fused=Array.isArray(fusion.points) ? fusion.points : [];
  const tracking=vio.length>0 || counts.estimates>0;
  byId('vio').textContent = tracking ? (data.display_zero ? 'VIO 已归零' : 'VIO 有输出') : t.estimator_ready ? 'VIO 已初始化' : 'VIO 等待';
  const hover=['HOVER','HOLD'].includes(t.mode) && t.visual_hover;
  const lock=hover && t.visual_hover.active;
  byId('mode').textContent = (modes[t.mode] || '—')+(hover?(lock?' · 视觉锁定':' · 仿真反馈'):'');
  byId('mode').title = lock ? '双目测得的水平偏移 '+
    t.visual_hover.measurement.offset_body_m.map(v=>v.toFixed(2)).join(' / ')+' m' : '';
  const note=byId('note');
  const phaseWarning = t.note==='Phase timed out; holding position' ? '阶段超时，已悬停' :
    t.note==='Landing alignment lost; realign' ? '着陆偏差过大，正在重新对准' : '';
  note.textContent = t.receiver?.error || (error ? t.note : phaseWarning || (t.playing && !t.controls_ready ? t.gate_reason : ''));
  note.hidden = !note.textContent;

  byId('alt').textContent = t.position_m?.[2].toFixed(2) ?? '—';
  byId('position').textContent = t.position_m?.map(n=>n.toFixed(2)).join(' / ') ?? '—';
  byId('position').title = t.target_m ? '目标 X / Y / Z · '+t.target_m.map(n=>n.toFixed(2)).join(' / ')+' m' : 'X / Y / Z';
  byId('speed').textContent = t.velocity_m_s ? Math.hypot(...t.velocity_m_s).toFixed(2) : '—';
  byId('speed').title = t.flight_limits ? '自动限速 · 水平 '+t.flight_limits.horizontal_m_s.toFixed(1)+' · 爬升 '+t.flight_limits.climb_m_s.toFixed(1)+' m/s' : '';
  byId('simTime').textContent = t.simulation_s?.toFixed(1) ?? '—';
  const route=t.route;
  byId('routeProgress').textContent = route?.total ? Math.min(route.total,Math.max(0,route.index+1))+'/'+route.total : '—';
  byId('frameCount').textContent = t.frames ?? counts.frames ?? '—';
  byId('imuCount').textContent = t.imu_samples ?? counts.imu ?? '—';
  byId('poseCount').textContent = counts.estimates ?? (tracking?'—':0);
  byId('output').textContent = t.sequence || data.output_dir || '';
  byId('writeHealth').textContent = t.telemetry_write_failures ? '遥测写入重试 '+t.telemetry_write_failures+' 次' : '';
  const primary = {laser:'激光',stereo:'双目',barometer:'气压',inertial:'惯性'};
  const heightSource = primary[fusion.status?.primary] || '等待观测';
  byId('heightStatus').textContent = fused.length ? '融合主源 · '+heightSource+
    (fusion.status?.stereo_laser_disagreement ? ' · 双目/激光偏差' : '') :
    (vio.length ? (data.display_zero ? 'OpenVINS · 手动归零' : 'OpenVINS · 首帧对齐') : '等待高度观测');
  byId('heightStatus').title = fusion.status ? '双目有效匹配 '+Math.round(fusion.status.stereo_valid_ratio*100)+'% · 深度内点 '+Math.round(fusion.status.stereo_inlier_ratio*100)+'%'+(fusion.status.stereo_laser_disagreement?' · 双目与激光相差超过 5 cm':'') : '';
  if (t.imu_noise) {
    const n=t.imu_noise;
    byId('noiseState').textContent = n.enabled && n.scale>0 ? '已开启 · '+n.scale+'×' : '已关闭';
    byId('noiseState').title = '白噪声标准差 · 陀螺 '+n.gyro_white_std_rad_s.toFixed(5)+' rad/s · 加速度 '+n.accel_white_std_m_s2.toFixed(4)+' m/s²';
    if (!noiseDirty) {
      byId('noiseEnabled').checked = n.enabled;
      byId('noiseScale').value = n.scale;
    }
  }
  updateLog(t.events || []);
  chartData = {telemetry:t,actual:t.height_history || [],vio,fused};
  drawMap(t);
  drawHeight(chartData.actual,vio,fused);
}

async function poll() {
  try {
    const response = await fetch('/api/status',{signal:AbortSignal.timeout(2500)});
    if (!response.ok) throw Error('读取遥测失败');
    updateStation(await response.json());
  } catch {
    byId('connection').textContent = '连接中断';
    byId('connection').dataset.state = 'error';
    for (const button of document.querySelectorAll('.control')) button.disabled = true;
    byId('noiseEnabled').disabled = true;
    byId('windEnabled').disabled = true;
    stopVelocity(false);
  } finally { setTimeout(poll,400); }
}
poll();
