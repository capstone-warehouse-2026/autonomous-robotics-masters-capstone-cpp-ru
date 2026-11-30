'use strict';
const $ = id => document.getElementById(id);
const NS = 'http://www.w3.org/2000/svg';
const phase = {waiting:'Ожидание',parking:'Освобождает станцию',navigating:'Едет на станцию',arrived:'Прибыл',to_pickup:'К месту погрузки',loading:'Погрузка',to_dropoff:'Доставка',unloading:'Разгрузка',delivered:'Доставлено'};
const status = {waiting:'Ожидание миссии',waiting_inputs:'Ожидание свежей локализации · движение заблокировано',running:'Миссия выполняется',completed:'Все заявки выполнены',stopping:'Остановка',cancelled:'Отменено',fault:'Миссия остановлена с ошибкой'};
let info, state, selected = null, elapsed = 0, playing = true, lastTick = performance.now(), revision = 0, view, hovered = null, hoverPosition;
const svg = $('map'), cards = new Map(), robotNodes = new Map();
function node(tag, attrs = {}, text) {
  const el = document.createElementNS(NS, tag);
  for (const [key,value] of Object.entries(attrs)) el.setAttribute(key,value);
  if (text !== undefined) el.textContent = text;
  return el;
}
const point = (x,y) => [(x-info.map.origin[0])/info.map.resolution, info.map.height-(y-info.map.origin[1])/info.map.resolution];
const station = id => info.stations.find(s => s.id === id);
const stationName = id => station(id)?.name || id || '—';
const clockText = value => `${Math.floor(value/60).toString().padStart(2,'0')}:${Math.floor(value%60).toString().padStart(2,'0')}`;
function units() { return Math.max(view[2]/Math.max(svg.clientWidth,1),view[3]/Math.max(svg.clientHeight,1)); }
function fit() { view = [-16,-16,info.map.width+32,info.map.height+32]; draw(); }
function zoom(factor, center) {
  const [x,y,w,h] = view;
  if (w*factor < 35 || w*factor > info.map.width*3) return;
  const [cx,cy] = center || [x+w/2,y+h/2];
  view = [cx+(x-cx)*factor,cy+(y-cy)*factor,w*factor,h*factor]; draw();
}
function selectRobot(id) { selected = selected === id ? null : id; draw(); renderCards(); }
function label(parent,x,y,text,color='#32465f',anchor='start') {
  parent.append(node('text',{x,y,fill:color,'text-anchor':anchor,'font-size':13*units(),'font-weight':600,'paint-order':'stroke',stroke:'#fff','stroke-width':3*units(),'stroke-linejoin':'round'},text));
}
function draw() {
  if (!info || !view) return;
  svg.setAttribute('viewBox',view.join(' '));
  const u=units();
  for (const id of ['trails-layer','paths-layer','stations-layer','goals-layer']) $(id).replaceChildren();
  if ($('show-stations').checked) for (const s of info.stations) {
    const [x,y]=point(s.x,s.y), g=node('g');
    g.append(node('rect',{x:x-4*u,y:y-4*u,width:8*u,height:8*u,rx:2*u,fill:s.kind==='warehouse'?'#768397':'#fff',stroke:'#566a84','stroke-width':1.5*u}));
    const left=x>info.map.width*.78;
    label(g,x+(left?-9:9)*u,y-9*u,s.name,'#425771',left?'end':'start');
    $('stations-layer').append(g);
  }
  if (!state) return;
  const mode=$('path-mode').value;
  for (const r of state.robots) {
    const opacity=selected && selected!==r.id ? .23 : 1;
    function path(values,parent,dashed,alpha,width) {
      if (values.length<2) return;
      parent.append(node('polyline',{points:values.map(p=>point(...p).join(',')).join(' '),fill:'none',stroke:r.color,'stroke-width':width*u,'stroke-dasharray':dashed?`${7*u} ${5*u}`:'none','stroke-linejoin':'round','stroke-linecap':'round',opacity:alpha*opacity}));
    }
    if ($('show-trails').checked) path(r.trail,$('trails-layer'),false,.28,6);
    if (mode==='both'||mode==='independent') path(r.independent,$('paths-layer'),true,.65,2.5);
    if (mode==='both'||mode==='resolved') path(r.planned,$('paths-layer'),false,.9,3);
    const target=station(r.target);
    if (target) {
      const [x,y]=point(target.x,target.y);
      $('goals-layer').append(node('circle',{cx:x,cy:y,r:12*u,fill:'none',stroke:r.color,'stroke-width':2*u,opacity}));
    }
    if (!r.pose) {robotNodes.get(r.id)?.remove();robotNodes.delete(r.id);continue;}
    const [x,y]=point(r.pose.x,r.pose.y);
    let g=robotNodes.get(r.id);
    const fresh=!g;
    if(fresh){g=node('g');robotNodes.set(r.id,g);$('robots-layer').append(g);}
    g.replaceChildren();
    const attrs={transform:`translate(${x} ${y})`,tabindex:0,role:'button','aria-label':`${r.id}: ${phase[r.phase]}, цель ${stationName(r.target)}`,opacity:r.stale?.4:opacity,'data-robot':r.id,style:'cursor:pointer'};
    for(const [key,value] of Object.entries(attrs))g.setAttribute(key,value);
    g.append(node('circle',{r:17*u,fill:'transparent'}));
    if (selected===r.id) g.append(node('circle',{r:17*u,fill:r.color,opacity:.16}));
    g.append(node('circle',{r:11*u,fill:r.color,stroke:'white','stroke-width':2.5*u}));
    g.append(node('path',{d:`M ${7*u} 0 L ${-4*u} ${-4*u} L ${-4*u} ${4*u} Z`,fill:'white',transform:`rotate(${-r.pose.yaw*180/Math.PI})`}));
    label(g,16*u,4*u,r.id,r.color);
    if(fresh){g.addEventListener('pointerenter',e=>{hovered=r.id;tooltip(e.clientX,e.clientY);});
    g.addEventListener('pointermove',e=>tooltip(e.clientX,e.clientY));
    g.addEventListener('pointerleave',()=>{hovered=null;$('tooltip').hidden=true;});
    g.addEventListener('click',()=>selectRobot(r.id));
    g.addEventListener('keydown',e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();selectRobot(r.id);}});
    g.addEventListener('focus',()=>{hovered=r.id;const rect=g.getBoundingClientRect();tooltip(rect.right,rect.bottom);});
    g.addEventListener('blur',()=>{hovered=null;$('tooltip').hidden=true;});
    }
  }
  $('selection').textContent=selected?`Выбран ${selected}`:'Все роботы';
}
function tooltip(clientX,clientY) {
  hoverPosition=[clientX,clientY];
  const r=state?.robots.find(r=>r.id===hovered); if(!r) return;
  const box=$('tooltip'); box.replaceChildren();
  const title=document.createElement('strong');title.textContent=r.id;box.append(title);
  for(const text of [`${phase[r.phase]} · ${r.stale?'данные устарели':'координаты доступны'}`,`Цель: ${stationName(r.target)}`,`Заявка: ${r.job||'—'}`,r.pose?`x ${r.pose.x.toFixed(2)} м · y ${r.pose.y.toFixed(2)} м`:'Ожидание координат']) {
    const line=document.createElement('div');line.textContent=text;box.append(line);
  }
  box.hidden=false;
  const rect=$('stage').getBoundingClientRect();
  box.style.left=`${Math.max(8,Math.min(clientX-rect.left+15,rect.width-box.offsetWidth-8))}px`;
  box.style.top=`${Math.max(8,Math.min(clientY-rect.top+15,rect.height-box.offsetHeight-8))}px`;
}
function renderCards() {
  if(!state) return;
  for(const r of state.robots) {
    let card=cards.get(r.id);
    if(!card){card=document.createElement('button');card.className='robot-card';card.addEventListener('click',()=>selectRobot(r.id));cards.set(r.id,card);$('robots').append(card);}
    card.classList.toggle('active',selected===r.id);card.setAttribute('aria-pressed',String(selected===r.id));
    card.style.borderLeft=`4px solid ${r.color}`;
    const texts=[r.id,`${phase[r.phase]}${r.stale?' · нет свежих координат':''}`,`Цель: ${stationName(r.target)}`,r.job||'Нет назначенной заявки'];
    if(card.dataset.content!==texts.join('|')) {
      card.replaceChildren();texts.forEach((text,i)=>{const e=document.createElement(i===0?'strong':'div');e.textContent=text;if(i>0)e.className='muted';card.append(e);});card.dataset.content=texts.join('|');
    }
  }
}
function renderStations() {
  $('stations').replaceChildren();const query=$('station-search').value.toLowerCase();
  for(const [kind,title] of [['warehouse','Станции склада'],['mission','Точки демонстрации']]) {
    const items=info.stations.filter(s=>s.kind===kind && `${s.name} ${s.id}`.toLowerCase().includes(query));
    if(!items.length) continue;
    const heading=document.createElement('p');heading.className='station-group';heading.textContent=title;$('stations').append(heading);
    for(const s of items){const button=document.createElement('button');button.className='station-row';button.textContent=s.name;button.title=`${s.id}: ${s.x}, ${s.y} м`;button.addEventListener('click',()=>{const [x,y]=point(s.x,s.y);view=[x-95,y-95,190,190];$('show-stations').checked=true;draw();});$('stations').append(button);}
  }
}
async function get(url) {const response=await fetch(url,{cache:'no-store'});if(!response.ok)throw Error(`HTTP ${response.status}`);return response.json();}
function showState() {
  renderCards();draw();renderOrders();
  if(hovered && hoverPosition) tooltip(...hoverPosition);
  $('delivered').textContent=`${state.delivered} / ${state.total_jobs}`;
  const dispatcher=state.dispatcher==='dqn'?'DQN + matching':state.dispatcher==='hungarian'?'Hungarian':'Ожидание диспетчера';
  $('method').textContent=`${dispatcher}${state.method?` + ${state.method.toUpperCase()}`:''}${state.dispatch_fallbacks?` · fallback: ${state.dispatch_fallbacks}`:''}`;
  $('conflicts').textContent=state.initial_conflicts==null?'—':`${state.initial_conflicts} → ${state.final_conflicts ?? '—'}`;
  $('connection').textContent=state.clock_fresh?'Данные получены':'Нет свежих данных симуляции';
  $('connection').style.color=state.clock_fresh?'#547268':'#b14a31';
  $('live-status').textContent=status[state.status]||state.status;
  $('live-time').textContent=`Время симуляции: ${state.sim_time.toFixed(1)} с`;
  $('time-readout').textContent=`${clockText(elapsed)} / ${clockText(info.duration)}`;
  $('timeline').value=elapsed;
  $('map-caption').textContent=`SLAM-карта · ${status[state.status]||state.status} · план ${state.plan_id||'—'}, шаг ${state.step}`;
}
async function poll() {
  const now=performance.now();
  if(info.mode==='replay'&&playing){elapsed=Math.min(info.duration,elapsed+(now-lastTick)/1000*Number($('speed').value));if(elapsed===info.duration){playing=false;$('play').textContent='Сначала';}}
  lastTick=now;
  const requestRevision=revision;
  try {const next=await get(`/api/state?t=${elapsed}`);if(requestRevision===revision){state=next;showState();}$('error-banner').hidden=true;}
  catch(error){$('connection').textContent='Связь потеряна';$('error-banner').textContent=`Сервер недоступен. Последние положения не обновляются. ${error.message}`;$('error-banner').hidden=false;}
  setTimeout(poll,200);
}
async function init() {
  info=await get('/api/info');
  while(!info.ready){
    $('connection').textContent='Ожидание карты и состояния флота из ROS…';
    await new Promise(resolve=>setTimeout(resolve,500));
    info=await get('/api/info');
  }
  $('map-raster').setAttribute('href',`/api/map.png?ready=${Date.now()}`);
  $('mode').textContent=info.mode==='live'?'ПРЯМОЙ ЭФИР':'ЗАПИСЬ';$('mode').className=`badge ${info.mode}`;
  $('source').textContent=info.position_source;$('robot-count').textContent=info.robots.length;$('station-count').textContent=info.stations.length;
  $('episode').textContent=`${info.episode_id} · ${info.run}`;
  $('map-info').textContent=`${info.map.width} × ${info.map.height} ячеек, ${info.map.resolution*100} см/ячейка. Система координат map, метры.`;
  $('map-raster').setAttribute('width',info.map.width);$('map-raster').setAttribute('height',info.map.height);
  $('playback').hidden=info.mode!=='replay';$('live-panel').hidden=info.mode!=='live';$('timeline').max=info.duration;
  renderStations();fit();initOrders();
  for(const id of ['path-mode','show-trails','show-stations'])$(id).addEventListener('change',draw);
  $('station-search').addEventListener('input',renderStations);$('fit').addEventListener('click',fit);
  $('zoom-in').addEventListener('click',()=>zoom(.8));$('zoom-out').addEventListener('click',()=>zoom(1.25));
  $('play').addEventListener('click',()=>{if(elapsed>=info.duration){elapsed=0;revision++;}playing=!playing;lastTick=performance.now();$('play').textContent=playing?'Пауза':'Продолжить';});
  $('timeline').addEventListener('input',()=>{elapsed=Number($('timeline').value);revision++;lastTick=performance.now();});
  window.addEventListener('resize',draw);
  const svgPoint=e=>{const p=svg.createSVGPoint();p.x=e.clientX;p.y=e.clientY;return p.matrixTransform(svg.getScreenCTM().inverse());};
  svg.addEventListener('wheel',e=>{e.preventDefault();const p=svgPoint(e);zoom(e.deltaY>0?1.1:1/1.1,[p.x,p.y]);},{passive:false});
  let drag=null;
  svg.addEventListener('pointerdown',e=>{if(e.target.closest('[data-robot]'))return;drag={x:e.clientX,y:e.clientY,view:[...view],scale:units()};svg.setPointerCapture(e.pointerId);});
  svg.addEventListener('pointermove',e=>{if(!drag)return;view=[drag.view[0]-(e.clientX-drag.x)*drag.scale,drag.view[1]-(e.clientY-drag.y)*drag.scale,...drag.view.slice(2)];draw();});
  const endDrag=()=>{drag=null;};svg.addEventListener('pointerup',endDrag);svg.addEventListener('pointercancel',endDrag);
  lastTick=performance.now();poll();
}
init().catch(error=>{$('error-banner').hidden=false;$('error-banner').textContent=`Не удалось открыть панель: ${error.message}`;});

// Requests are kept intact across uncertain network outcomes; ROS deduplicates
// them by request_id. No optimistic assignment or delivery is displayed.
let drafts=[], pendingSubmission=null, submitting=false, finishPending=false;
const jobNames={unreleased:'В очереди',released:'Ожидает назначения',active:'К месту загрузки',picked:'Доставка',delivered:'Доставлено',arrived:'Прибыл',failed:'Ошибка'};
function newJob(pickup,dropoff,due=300){return {id:`job_${crypto.randomUUID().slice(0,8)}`,pickup,dropoff,due_in:due};}
function jobRoute(job){return job.kind==='navigate'?`Доехать: ${stationName(job.dropoff)}`:`${stationName(job.pickup)} → ${stationName(job.dropoff)}`;}
function renderDrafts(){
  $('draft-jobs').replaceChildren();
  for(const [i,job] of drafts.entries()){
    const row=document.createElement('div');row.className='draft-job';
    const text=document.createElement('span');text.textContent=`${jobRoute(job)} · ${job.requested_robot||'Авто'} · ${job.due_in} с`;
    const remove=document.createElement('button');remove.textContent='Убрать';remove.disabled=!!pendingSubmission||submitting;
    remove.addEventListener('click',()=>{drafts.splice(i,1);renderDrafts();});row.append(text,remove);$('draft-jobs').append(row);
  }
  renderOrders();
}
function renderOrders(){
  if(!info?.controls_enabled)return;
  const ready=!!state?.accepting_jobs;
  $('intake-status').textContent=ready?'Приём заявок открыт':state?.status==='waiting_inputs'?'Ожидание локализации':state?.coordinator_fresh?'Приём заявок закрыт':'Ожидание координатора';
  $('submit-jobs').disabled=submitting||!drafts.length||(!ready&&!pendingSubmission);
  $('submit-jobs').textContent=pendingSubmission?'Повторить отправку':`Отправить заявки (${drafts.length})`;
  $('demo-jobs').disabled=submitting||!!pendingSubmission;
  $('demo-navigation').disabled=submitting||!!pendingSubmission;
  $('finish-session').disabled=finishPending||submitting||!!pendingSubmission||!ready;
  for(const el of $('order-form').elements)el.disabled=submitting||!!pendingSubmission;
  const rows=state?.job_status||[];
  const signature=JSON.stringify(rows);
  if($('job-rows').dataset.content===signature)return;
  $('job-rows').dataset.content=signature;$('job-rows').replaceChildren();
  for(const job of rows){
    const row=document.createElement('tr');row.className=`job-${job.state}`;
    const label=job.kind==='navigate'&&job.state==='active'?'Едет на станцию':jobNames[job.state]||job.state;
    for(const value of [job.id,jobRoute(job),job.robot_id||job.requested_robot||'—',label]){
      const cell=document.createElement('td');cell.textContent=value;row.append(cell);
    }
    $('job-rows').append(row);
  }
}
async function postCommand(path,payload){
  const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json','X-Fleet-Token':info.control_token},body:JSON.stringify(payload)});
  const result=await response.json();
  return {result,status:response.status};
}
function initOrders(){
  $('order-panel').hidden=!info.controls_enabled;$('jobs-panel').hidden=!info.controls_enabled;
  if(!info.controls_enabled)return;
  for(const id of ['pickup','dropoff'])for(const s of info.stations.filter(s=>s.kind==='mission')){
    const option=document.createElement('option');option.value=s.id;option.textContent=s.name;$(id).append(option);
  }
  $('dropoff').selectedIndex=Math.min(1,$('dropoff').options.length-1);
  for(const robot of info.robots){
    const option=document.createElement('option');option.value=robot;option.textContent=robot;$('requested-robot').append(option);
  }
  $('task-kind').addEventListener('change',()=>{
    const navigation=$('task-kind').value==='navigate';
    $('pickup-field').hidden=navigation;
    $('destination-label').textContent=navigation?'Доехать до станции':'Доставить на станцию';
  });
  $('order-form').addEventListener('submit',e=>{
    e.preventDefault();if(pendingSubmission||submitting)return;
    const navigation=$('task-kind').value==='navigate';
    if(!navigation&&$('pickup').value===$('dropoff').value){$('order-message').textContent='Выберите разные станции загрузки и доставки.';return;}
    if(drafts.length>=50){$('order-message').textContent='В одной отправке может быть не более 50 заявок.';return;}
    drafts.push({...newJob(navigation?'':$('pickup').value,$('dropoff').value,Number($('due-in').value)),kind:$('task-kind').value,requested_robot:$('requested-robot').value});renderDrafts();
  });
  $('demo-navigation').addEventListener('click',()=>{
    if(pendingSubmission||submitting)return;
    if(!['west','east','north'].every(id=>station(id))||!['robot_1','robot_2','robot_3'].every(id=>info.robots.includes(id))){$('order-message').textContent='Пример рассчитан на общий склад с тремя роботами.';return;}
    drafts=['east','west','north'].map((target,i)=>({...newJob('',target),kind:'navigate',requested_robot:`robot_${i+1}`}));
    renderDrafts();$('order-message').textContent='Три проезда подготовлены. Нажмите «Отправить заявки». Встречный конфликт демонстрируется из начальных позиций.';
  });
  $('demo-jobs').addEventListener('click',()=>{
    if(pendingSubmission)return;
    const required=['west','east','south','north'];
    if(!required.every(id=>station(id))){$('order-message').textContent='Пример доступен в общем складе с четырьмя точками демонстрации.';return;}
    drafts=[newJob('west','east'),newJob('east','west'),newJob('south','north')];renderDrafts();
    $('order-message').textContent='Три заявки подготовлены. Нажмите «Отправить заявки».';
  });
  $('submit-jobs').addEventListener('click',async()=>{
    if(submitting||!drafts.length)return;
    pendingSubmission ||= {request_id:crypto.randomUUID(),jobs:structuredClone(drafts)};
    submitting=true;renderOrders();$('order-message').textContent='Ожидание подтверждения координатора…';
    try{
      const {result,status}=await postCommand('/api/jobs',pendingSubmission);
      if(result.accepted){drafts=[];pendingSubmission=null;renderDrafts();$('order-message').textContent='Заявки приняты. Назначения и выполнение появятся в таблице.';}
      else{
        if(status<500)pendingSubmission=null;
        $('order-message').textContent=`${result.message}${status>=500?' Повторите отправку: дубликаты не создаются.':''}`;
      }
    }catch(error){$('order-message').textContent='Связь потеряна. Повторите отправку для проверки приёма; повтор не создаст дубликаты.';}
    finally{submitting=false;renderDrafts();}
  });
  $('finish-session').addEventListener('click',async()=>{
    finishPending=true;renderOrders();
    try{const {result}=await postCommand('/api/finish',{});$('order-message').textContent=result.accepted?'Приём закрыт. Роботы завершат принятые заявки, затем остановятся.':result.message;}
    catch(error){$('order-message').textContent='Не получено подтверждение завершения смены. Повторите команду.';}
    finally{finishPending=false;renderOrders();}
  });
  renderDrafts();
}
