'use strict';
const $=id=>document.getElementById(id), clone=x=>JSON.parse(JSON.stringify(x));
const token=document.querySelector('meta[name=key]').content;
let meta,p,dirty=false,tab='limits',mode='log',trace=null,idx=0,playing=null,follow=true,fetching=false;
let selection='flat',draftTimer,seq=0,busy=false,valid=false,logRev=0,simResult=null;
const axes=[35,0,0],buttons={Up:'↑',Down:'↓',Left:'←',Right:'→'};
const label=s=>s.split('+').map(k=>buttons[k]||k).join(' + ');
const short=id=>id?id.slice(0,10):'未找到';
const fmt=(n,d=2)=>Number.isFinite(n)?n.toFixed(d):'—';
const actionList=()=>meta.order.map(k=>[k,meta.actions[k]]);
const input=()=>({profile:p,axes:axes.map(v=>v/100),combo:p.bindings[selection],boost:$('full').checked,seed:Number($('seed').value)});
function element(name,text,css){
  const el=document.createElement(name);
  if(text!==undefined)el.textContent=text;
  if(css)el.className=css;
  return el;
}
function button(text,cb){const b=element('button',text);b.onclick=cb;return b}
function msg(text,bad=false){$('message').textContent=text;$('message').className=bad?'err':''}
function linkStatus(ok){
  $('connection').classList.toggle('err',!ok);
  $('connection').textContent=ok?(meta?.location==='Orin'?'Orin · Wi-Fi':'本机离线'):'连接中断';
}
async function api(path,body={}){
  let r;
  try{r=await fetch('/api/'+path,{method:'POST',headers:{'X-Console':token,'Content-Type':'application/json'},body:JSON.stringify(body)})}
  catch(e){linkStatus(false);throw Error('无法连接控制台。保留草稿并检查启动窗口。')}
  if(r.status===503 && path!=='sim')linkStatus(false);
  if(r.status===403)throw Error('会话已更新，请导出草稿后刷新');
  const data=await r.json();
  if(!r.ok)throw Error(data.error||'请求被拒绝');
  if(path!=='sim')linkStatus(true);
  return data;
}
function cells(id,values){
  $(id).replaceChildren(...values.map(([k,v])=>{const a=element('div');a.append(element('small',k),element('strong',v));return a}));
}
function listRow(title,sub,end){
  const w=element('div',undefined,'list'),t=element('div',title);
  t.append(element('small',sub));w.append(t);
  if(end)w.append(end);return w;
}

const nodes=[
  ['WAIT','等待',0,0],['GETUP','起身',1,0],['SETTLE','稳定',2,0],['STAND','站立',3,0],['FLAT','平地',4,0],['RETURN','回站',5,0],
  ['STOP','停止',0,1],['AM','七动作',1,1],['FLIP','后空翻',2,1],['PREP','双足准备',3,1],['RISE','转双足',4,1],['GLIDE','滑行',5,1],
  ['DAMP','阻尼',0,2],['LOWER','趴下',1,2],['LAND','转四足',5,2]];
function makeGraph(){
  const svg=['<svg viewBox="0 0 710 224" role="img" aria-label="FSM03 状态转移图"><defs><marker id="end" orient="auto" markerWidth="5" markerHeight="6" refX="4.5" refY="3"><path d="M0,0 L5,3 L0,6Z" fill="#95a9b6"/></marker></defs>'];
  for(let j=0;j<5;j++)svg.push('<path class="edge" d="M'+(104+j*119)+' 36h23"/>');
  for(const path of ['M651 14V4H413V14','M413 58v31','M461 111h23','M580 111h23','M651 133v31','M699 186H706V36H699',
    'M365 50L294 89','M365 44H354V73H175V89','M386 58V151H175V164','M127 186H104','M56 164V133','M56 58v31']){
      svg.push('<path class="edge" d="'+path+'"/>')
  }
  for(const [k,name,x,y] of nodes){
    svg.push('<g id="n'+k+'" transform="translate('+(8+x*119)+' '+(14+y*75)+')"><rect width="96" height="44" rx="8"/><text x="48" y="18">'+k+'</text><text x="48" y="35" class="sub">'+name+'</text></g>');
  }
  svg.push('<text class="sub" x="409" y="184">FLAT → RETURN → STAND → FLIP</text><text class="sub" x="409" y="201">翻转前先回站 · 七动作仅限仿真</text></svg>');
  $('map').innerHTML=svg.join('');
}
function highlight(state,visited,hint){
  const mapState=s=>s?.startsWith('AM_')?'AM':s;
  $('state').textContent=state||'—';$('hint').textContent=hint||'';
  const set=new Set(visited.map(mapState));
  for(const [k] of nodes){
    const g=$('n'+k);g.classList.toggle('seen',set.has(k));g.classList.toggle('active',mapState(state)===k);g.classList.toggle('stop',k==='STOP')
  }
}
function showMode(next){
  mode=next;
  document.querySelectorAll('#mode button').forEach(b=>b.classList.toggle('selected',b.dataset.mode===mode));
  $('log').hidden=mode!=='log';$('sim').hidden=mode!=='sim';
  $('graphNote').textContent=mode==='log'?'现场记录不应用草稿按键':(meta.runtime.fsm===meta.catalog.fsm?'状态图显示最近一次仿真':'现场和仿真 FSM 版本不同');
  $('source').textContent=mode==='log'?'记录状态':'本机仿真';
  if(mode==='log'){drawLog();poll()}else{pause();drawSim();preview()}
}
function drawSim(){
  if(mode!=='sim')return;
  $('scope').textContent='离线 FSM03 · wide.xml';
  if(!simResult){highlight(null,[],busy?'MuJoCo 计算中…':'选择按键后运行试验');return}
  const r=simResult,states=r.events.flatMap(row=>row.slice(0,2));
  highlight(r.final||states.at(-1),states,r.ok?'已走完路线 · '+r.model:'未完成 · '+(r.reason||r.fault||'检查回站条件'));
}
function drawLog(){
  if(mode!=='log')return;
  const rows=trace?.rows||[],part=rows.slice(0,idx+1),r=part.at(-1);
  const latest=[...part].reverse(),sample=latest.find(x=>x.event==='TELEM')||{};
  const ended=latest.find(x=>['HARD_STOP','TX_CLOSED','ABORT'].includes(x.event));
  const q=latest.find(x=>x.state);
  highlight(ended?'STOP':q?.state,part.map(x=>x.state).filter(Boolean),
    ended?('末状态 '+(q?.state||'—')+' · '+(ended.why||ended.fault||ended.event)):(r?.event||'没有可用记录'));
  $('scope').textContent=trace?.status||'暂无记录';
  $('seek').max=Math.max(0,rows.length-1);$('seek').value=idx;
  $('counter').textContent=rows.length?(idx+1)+' / '+rows.length:'—';
  $('stamp').textContent=fmt((r?.ns-rows[0]?.ns)/1e9,2)+' s';
  const key=latest.find(x=>x.event==='KEY'&&Number.isInteger(x.keys));
  $('keySample').textContent=key?'最近按键记录　掩码 '+key.keys+'　摇杆 '+(key.axes?.map(n=>fmt(n)).join(' / ')||'无数据'):'当前片段没有按键记录';
  $('tryKey').disabled=!key;
  $('tryKey').onclick=async()=>{
    pause();follow=false;drawLog();
    try{
      const ans=await api('preview',{profile:p,axes:key.axes||[0,0,0],boost:false,bits:key.keys});
      const what=meta.actions[ans.action]?.[0]||(ans.action==='idle'?'已松键':'无绑定');
      $('decoded').textContent='掩码 '+key.keys+' 在草稿中对应「'+what+'」。'+(key.axes?'按平地包络换算 vx / vy / wz　'+ans.command.map(n=>fmt(n,3)).join(' / '):'此拍没有摇杆数据。')+'　仅解析输入，不触发动作。';
      $('decoded').hidden=false
    }catch(e){msg(e.message,true)}
  };
  cells('facts',[['姿态 up',fmt(sample.up,3)],['轮速 rad/s',fmt(sample.dqw)],['腿速 rad/s',fmt(sample.dqleg)],['反馈 ms',fmt(sample.feedback_ms)],['按键掩码',r?.keys??sample.keys??'—']]);
  $('cursor')?.setAttribute('transform','translate('+(640*idx/Math.max(1,rows.length-1))+',0)');
  const version=rows.find(x=>x.runtime_sha256)?.runtime_sha256;
  $('statusLine').textContent=(trace?.partial?'部分记录 · ':'')+(trace?.bad?'跳过 '+trace.bad+' 条异常行 · ':'')+
      (trace?.id?'日志 '+short(version)+' · '+(trace.age<0?'时钟偏差':Math.floor(trace.age)+' 秒前更新'):'暂无日志')+
      (version&&version!==meta.runtime.field?' · 与现场清单不同':'');
  $('follow').classList.toggle('selected',follow);
}
function chart(){
  const rows=trace.rows,max=Math.max(1,...rows.map(r=>Number(r.dqw)||0));
  const pts=[],ev=[];
  rows.forEach((r,i)=>{
    if(Number.isFinite(r.dqw))pts.push((i*640/Math.max(rows.length-1,1)).toFixed(1)+','+(55-52*r.dqw/max).toFixed(1));
    if(['FSM','HARD_STOP','TX_CLOSED','ABORT','SESSION_READY','RC_LOST','RC_RESTORED'].includes(r.event)){
      const t=((r.ns-rows[0].ns)/1e9).toFixed(2);
      const b=button(t+'s   '+(r.prev?r.prev+' → '+r.state:r.event),()=>jump(i));b.append(element('small',r.why||r.fault||r.state||''));
      ev.push(b);
    }
  });
  $('events').replaceChildren(...(ev.length?ev.reverse():[element('p','此段未记录切换。')]));
  $('chart').innerHTML='<path d="M0 55H640 M0 29H640 M0 3H640" stroke="#dfebee"/><polyline fill="none" stroke="#00846c" stroke-width="1.65" points="'+pts.join(' ')+'"/><path d="M0 0V58" id="cursor" stroke="#d78b2d" stroke-width="3"/>';
}
function pause(){clearInterval(playing);playing=null;$('play').textContent='播放'}
function jump(i){pause();follow=false;logRev++;idx=i;$('decoded').hidden=true;drawLog()}
async function poll(){
  if(!meta||mode!=='log'||fetching||playing)return;
  if(!follow && trace?.id===$('trace').value)return;
  const rev=logRev;
  fetching=true;
  try{
    const t=await api('trace',{id:follow?'':$('trace').value,stamp:trace?.stamp});
    if(rev!==logRev||playing)return;
    if(t.unchanged){
      trace.age=t.age;
      if(follow)idx=Math.max(0,trace.rows.length-1);
      if(t.age>=2&&trace.status==='近期有更新')trace.status='历史记录'
    }
    else{
      trace=t;$('trace').replaceChildren(...t.files.map(v=>new Option(v,v)));$('trace').value=t.id;
      idx=Math.max(0,t.rows.length-1);chart()
    }
    drawLog();
  }catch(e){$('statusLine').textContent='记录更新失败 · '+e.message;$('scope').textContent='更新中断'}
  finally{fetching=false}
}
function setTab(id){
  tab=id;document.querySelectorAll('.tab').forEach(el=>el.hidden=el.id!==id);
  document.querySelectorAll('nav button').forEach(b=>b.classList.toggle('selected',b.dataset.tab===id));
}
function slider(id,key,title,min,max,value,cb){
  const wrap=element('div'),range=element('input'),n=element('input'),l=element('label',title);
  range.type='range';n.type='number';l.htmlFor=range.id=key;n.id=key+'Value';n.setAttribute('aria-label',title+'百分比');
  range.min=n.min=min;range.max=n.max=max;range.value=n.value=value;
  range.oninput=()=>{n.value=range.value;cb(+range.value)};
  n.onchange=()=>{range.value=n.value;n.value=range.value;cb(+range.value)};
  wrap.append(l,range,n,element('small','%'));$(id).append(wrap)
}
function drawControls(){
  $('name').value=p.name;$('boost').checked=p.boost;$('model').value=p.model;
  for(const id of ['pct','wheelScale','dead','bindings'])$(id).replaceChildren();
  for(const [k,t] of Object.entries({forward:'前进',reverse:'倒退',side:'横移',yaw:'转向',wheel:'输出系数',deadzone:'死区'})){
    slider(k==='wheel'?'wheelScale':k==='deadzone'?'dead':'pct',k,t,0,k==='deadzone'?30:100,p[k],v=>{p[k]=v;change()})
  }
  for(const [k,[title]] of actionList()){
    if(k==='am094')$('bindings').append(element('h3','AnyMotion · 仿真专用'));
    const row=element('div',undefined,'binding'),l=element('label',(k.startsWith('am')?k.slice(2)+' · ':'')+title);
    const s=element('select');s.id=l.htmlFor='key_'+k;
    const choices=k==='stop'?['X']:k==='boost'?['L1','R1']:meta.options.filter(v=>k==='flip'?v.startsWith('L1+R1+'):k.startsWith('am')||k==='rear'?v.includes('+'):true);
    choices.forEach(v=>s.add(new Option(label(v),v)));s.value=p.bindings[k];s.disabled=k==='stop';
    s.onchange=()=>{p.bindings[k]=s.value;change()};
    row.append(l,s);$('bindings').append(row)
  }
  $('historyList').replaceChildren(...meta.history.map(h=>listRow(h.name,short(h.id)+' · '+new Date(h.time).toLocaleString(),button(h.id===meta.id?'当前':'载入',async()=>{
    try{setDraft((await api('load',{id:h.id})).profile)}catch(e){msg(e.message,true)}
  }))));
  change()
}
function setDraft(profile){p=clone(profile);drawControls()}
function change(){
  $('decoded').hidden=true;
  dirty=JSON.stringify(p)!==JSON.stringify(meta.profile);
  $('rev').textContent=dirty?'未保存':short(meta.id);
  const b=p.bindings,all=Object.values(b);
  for(const [key,v] of Object.entries(b))$('key_'+key).parentElement.classList.toggle('conflict',all.indexOf(v)!==all.lastIndexOf(v));
  $('boostKey').textContent=b.boost;$('fullLabel').textContent='按住 '+b.boost+' 全速';
  $('full').disabled=!p.boost||selection==='boost';
  const [x,y,z]=meta.catalog.ranges;
  $('range').textContent='vx  '+fmt(x[0]*p.reverse/100)+' 至 '+fmt(x[1]*p.forward/100)+' m/s　vy ±'+fmt(y[1]*p.side/100)+' m/s　wz ±'+fmt(z[1]*p.yaw/100)+' rad/s';
  drawKeys();msg('');preview()
}
function drawKeys(){
  $('combos').replaceChildren(...actionList().map(([k,[t]])=>{
    const el=button(label(p.bindings[k])+' · '+t,()=>{selection=k;$('full').disabled=!p.boost||k==='boost';drawKeys();preview()});
    el.title=t;el.classList.toggle('selected',k===selection);return el
  }))
  $('combos').children[7].before(element('strong','AnyMotion · 仿真专用'))
}
function enable(ok){
  valid=ok;$('test').disabled=!valid||busy;$('save').disabled=!valid||!dirty;
}
function preview(){
  const id=++seq;enable(false);clearTimeout(draftTimer);
  draftTimer=setTimeout(async()=>{
    try{
      const r=await api('preview',input());if(seq!==id)return;
      enable(true);
      const flat=['flat','boost','return','flip'].includes(r.action);
      const [x,y,z]=flat?r.command:[null,null,null];
      cells('preview',[['vx · m/s',fmt(x)],['vy · m/s',fmt(y)],['wz · rad/s',fmt(z)],['轮速输出',flat?p.wheel+'%':'—']]);
      $('route').textContent=meta.actions[r.action][0]+'　'+(flat?(r.action==='flip'?'行走 → 回站 → 站稳 → 翻转 → 站立':'起身 → 平地行走 → 回站'):
        r.action==='rear'?'起身 → 双足 → 等待稳定 → 四足回站':r.action==='stop'?'等待 → 停止':r.action==='getup'?'等待 → 起身 → 站立':'起身 → AM7 → 回站')+'　·　'+short(r.revision);
    }catch(e){if(seq===id){enable(false);msg(e.message,true);$('route').textContent=e.message;$('preview').replaceChildren()}}
  },110)
}
async function simulate(){
  if(!valid||busy)return;
  busy=true;enable(valid);simResult=null;drawSim();
  const el=$('outcome');el.className='';el.textContent='MuJoCo 正在本机计算，等待状态机回站…';
  try{
    const r=await api('sim',input());simResult=r;drawSim();
    const events=r.events.map(e=>e[1]).join(' → ');
    el.className=r.ok?'':'err';
    el.replaceChildren(element('b',(r.ok?'试跑完成':'路线未完成')+' · '+short(r.revision)+' · seed '+r.seed),element('div',events));
    if(r.before!==undefined)el.append(element('div','平地轮速目标峰值 '+fmt(r.before)+' → '+fmt(r.after)+' rad/s'));
    if(r.peak!==undefined)el.append(element('div','全程反馈轮速峰值 '+fmt(r.peak)+' rad/s'));
    if(r.fault||r.reason)el.append(element('div',r.reason||r.fault));
    el.append(button('下载结果',()=>download('sim-'+r.revision+'.json',r)))
  }catch(e){el.textContent=e.message;el.className='err'}
  finally{busy=false;enable(valid);drawSim()}
}
function download(name,value){
  const a=element('a');a.download=name;a.href=URL.createObjectURL(new Blob([JSON.stringify(value,null,2)],{type:'application/json'}));a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1500)
}
async function save(){
  if(!dirty||!valid)return;
  $('save').disabled=true;
  const snapshot=JSON.stringify(p);
  try{
    const r=await api('save',{profile:p,base:meta.id});
    Object.assign(meta,r);
    setDraft(JSON.stringify(p)===snapshot?r.profile:p);
    msg('已保存到'+meta.location+' · '+short(r.id))
  }catch(e){msg(e.message,true);enable(valid)}
}
function displayBuilds(){
  const c=meta.catalog,r=meta.runtime;
  $('version').textContent='SIM '+short(c.fsm)+' / '+meta.location+' GLIDE-R2 '+short(r.fsm);
  $('builds').replaceChildren();
  const state=r.match===true?'FSM 与平地 ONNX 符合所读清单':r.match===false?'文件与现场包清单不符':'未找到现场包清单';
  $('builds').append(element('p',state,r.match?'':'err'));
  for(const [k,v] of [['仿真 FSM',c.fsm],[meta.location+' GLIDE-R2 FSM',r.fsm],['仿真发布清单',c.sim],['现场发布清单',r.field],['现场平地 ONNX',r.flat]]){
    $('builds').append(listRow(k,v||'未找到'))
  }
  if(r.fsm!==c.fsm)$('builds').prepend(element('p','现场 FSM 与离线基线有差异，试跑不代表现场版行为。','err'))
}
async function initConsole(){
  meta=await api('open');linkStatus(true);
  const c=meta.catalog,r=meta.runtime;
  $('where').textContent='保存到'+meta.location+'的独立调试目录。仅用于仿真，不改变现场控制器。';
  $('version').textContent='SIM '+short(c.fsm)+' / '+meta.location+' GLIDE-R2 '+short(r.fsm);
  for(const m of c.models){
    if(m.selectable)$('model').add(new Option(m.id,m.id));
    $('inventory').append(listRow(m.id+' · '+m.label,m.inputs+' → 16　SHA '+short(m.sha)))
  }
  displayBuilds();
  $('refresh').onclick=async()=>{
    try{meta.runtime=await api('inspect');displayBuilds();msg('已重新读取'+meta.location+'文件')}
    catch(e){msg(e.message,true)}
  };
  $('name').oninput=()=>{p.name=$('name').value;change()};
  $('model').onchange=()=>{p.model=$('model').value;change()};
  $('boost').onchange=()=>{p.boost=$('boost').checked;if(!p.boost)$('full').checked=false;change()};
  $('save').onclick=save;$('reset').onclick=()=>setDraft(meta.base);$('undo').onclick=()=>setDraft(meta.profile);
  $('export').onclick=()=>download('fsm03-config.json',p);
  $('exportLog').onclick=()=>{if(trace)download('fsm03-log.json',trace)};
  $('import').onclick=()=>$('file').click();
  $('file').onchange=async()=>{
    try{
      const f=$('file').files[0];if(!f||f.size>12000)throw Error('文件过大或未选文件');
      const q=JSON.parse(await f.text());
      await api('preview',{profile:q,axes:[0,0,0],boost:false,combo:''});setDraft(q)
    }catch(e){msg(e.message,true)}finally{$('file').value=''}
  };
  document.querySelectorAll('#mode button').forEach(b=>b.onclick=()=>showMode(b.dataset.mode));
  document.querySelectorAll('nav button').forEach(b=>b.onclick=()=>setTab(b.dataset.tab));
  $('full').onchange=preview;
  for(let j=101;j<=106;j++)$('seed').add(new Option(j,j));
  ['前进 vx','横移 vy','转向 wz'].forEach((t,i)=>slider('axes','axis'+i,t,-100,100,axes[i],v=>{axes[i]=v;preview()}));
  $('zero').onclick=()=>{for(let i=0;i<3;i++){$('axis'+i).value=$('axis'+i+'Value').value=axes[i]=0}preview()};
  $('test').onclick=simulate;
  $('seek').oninput=()=>jump(+$('seek').value);
  $('play').onclick=()=>{
    if(playing)return pause();if(!trace?.rows.length)return;
    follow=false;logRev++;$('decoded').hidden=true;if(idx===trace.rows.length-1)idx=0;
    $('play').textContent='暂停';
    const start=performance.now(),t0=trace.rows[idx].ns;
    playing=setInterval(()=>{
      const end=t0+(performance.now()-start)*1e6;
      while(idx+1<trace.rows.length&&(!trace.rows[idx+1].ns||trace.rows[idx+1].ns<=end))idx++;
      drawLog();if(idx+1===trace.rows.length)pause()
    },80)
  };
  $('trace').onchange=()=>{pause();follow=false;logRev++;$('decoded').hidden=true;poll()};
  $('follow').onclick=()=>{
    pause();follow=true;logRev++;$('decoded').hidden=true;
    idx=Math.max(0,(trace?.rows.length||0)-1);drawLog();poll()
  };
  makeGraph();setDraft(meta.profile);showMode('log');const ticker=setInterval(poll,1800);
  $('close').onclick=async()=>{
    if(dirty){msg('请先保存或撤销编辑',true);return}
    if(!confirm('关闭本机调试窗口的服务和连接？不影响现场控制器。'))return;
    try{
      await api('close');clearInterval(ticker);pause();
      document.querySelector('main').replaceChildren(element('p','调试服务已关闭。再次使用请双击启动脚本。'));
      $('connection').textContent='连接已结束'
    }catch(e){msg(e.message,true)}
  };
  window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue=''}})
}
initConsole().catch(e=>{linkStatus(false);msg(e.message,true)});
