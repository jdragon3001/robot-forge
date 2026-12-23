// The page the phone sees. One file, no internet needed.
#pragma once
static const char PAGE[] PROGMEM = R"HTML(<!doctype html><meta name=viewport content="width=device-width,initial-scale=1,user-scalable=no"><title>Robot</title>
<style>*{box-sizing:border-box}body{margin:0;background:#141210;color:#f4efe6;font:16px system-ui;text-align:center;touch-action:manipulation}
h1{font-size:20px;margin:14px 0 2px}#s{color:#b9ae9c;font-size:14px;min-height:20px}#b{background:#7d2218;border-radius:10px;padding:12px;margin:10px auto;max-width:380px}#pad{width:240px;height:240px;border-radius:50%;background:#26221d;margin:18px auto;position:relative;touch-action:none}
#dot{width:84px;height:84px;border-radius:50%;background:#ff7a2f;position:absolute;left:78px;top:78px;pointer-events:none}
button{background:#2f2a24;color:inherit;border:0;border-radius:10px;padding:13px 16px;margin:4px;font:inherit}button:active{background:#ff7a2f;color:#141210}
#off{background:#7d2218}details{margin:18px auto;max-width:420px;padding:0 12px 40px}input[type=range]{width:220px;accent-color:#ff7a2f;vertical-align:middle}.t{display:flex;align-items:center;justify-content:space-between}</style>
<h1 id=n>Robot</h1><div id=s>connecting</div><div id=b role=alert hidden></div><div id=pad role=application aria-label="drive"><div id=dot></div></div><div id=light hidden><button onclick="lit(!on)">Light</button><input type=range id=br min=5 max=100 aria-label="brightness"></div><div id=poses></div>
<button id=life hidden></button><button onclick="cmd('on')">Wake</button><button id=off onclick="cmd('off')">Motors off</button>
<details><summary>Trim the joints</summary><p>Press Centre first. Every servo turns to its middle and holds, and every joint should match the picture in the guide. Nudge the ones that do not, then save.</p><button onclick="cmd('pose zero')">Centre</button><button onclick="cmd('save')">Save</button><div id=tr></div></details>
<script>const $=i=>document.getElementById(i),q=u=>fetch(u).then(r=>r.text()),cmd=c=>q('/cmd?c='+encodeURIComponent(c)).then(t=>{$('s').textContent=t;const m=/mode=(\w+)/.exec(t),w={lowbatt:'Battery empty. Switch off now, then unplug and charge it. In 30 seconds this robot goes to sleep and this page stops.',nobatt:'No battery reading. The robot will not stand or walk: without it nothing protects the battery. Switch off and check the two sense resistors and their wire. On USB alone this message is normal.',off:'Motors are off. Press Wake.'}[m&&m[1]];if(m){$('b').textContent=w||'';$('b').hidden=!w}return t});
let x=0,y=0,held=false,busy=false,info;const pad=$('pad');
function mv(e){const r=pad.getBoundingClientRect();x=(e.clientX-r.left)/120-1;y=1-(e.clientY-r.top)/120;const l=Math.hypot(x,y);if(l>1){x/=l;y/=l}if(Math.abs(x)<.15)x=0;if(Math.abs(y)<.15)y=0;dot()}
function dot(){$('dot').style.left=78+x*78+'px';$('dot').style.top=78-y*78+'px'}
pad.onpointerdown=e=>{pad.setPointerCapture(e.pointerId);held=true;mv(e)};pad.onpointermove=e=>held&&mv(e);
pad.onpointerup=pad.onpointercancel=()=>{held=false;x=y=0;dot();cmd('stop')};
let on=false,alive=true,bright=null;const lit=v=>{on=v;cmd('light '+(v?'on':'off'))},sl=()=>$('life').textContent=alive?'Look around: on':'Look around: off';
setInterval(()=>{if(bright!==null&&!busy){const v=bright;bright=null;busy=true;cmd('light '+v).catch(()=>{}).finally(()=>busy=false)}},120);
const keys={ArrowUp:[0,1],ArrowDown:[0,-1],ArrowLeft:[-1,0],ArrowRight:[1,0]};onkeydown=e=>{if(keys[e.key]){[x,y]=keys[e.key];held=true;dot();e.preventDefault()}};onkeyup=e=>{if(keys[e.key]&&held)pad.onpointerup()};
setInterval(()=>{if(held&&!busy&&info){busy=true;cmd(info.fixed?`look ${(-x).toFixed(3)} ${y.toFixed(3)} 0.5`:`go ${(y*info.vx).toFixed(3)} ${(-x*info.wz).toFixed(3)} 0.5`).catch(()=>{}).finally(()=>busy=false)}},150);
setInterval(()=>{if(!held)cmd('status').catch(()=>$('s').textContent='no answer: is this phone on the robot\'s Wi-Fi?')},2000);
q('/info').then(t=>{info=JSON.parse(t);if(info.fixed){alive=info.life;$('life').hidden=false;sl();$('life').onclick=()=>{alive=!alive;cmd('life '+(alive?'on':'off'));sl()}}
if(info.light){[on]=info.light;$('br').value=info.light[1];$('light').hidden=false;$('br').oninput=()=>{on=true;bright=$('br').value}}
$('n').textContent=document.title=info.name;for(const p of info.poses){if(p=='zero')continue;const b=document.createElement('button');b.textContent=p.replace(/_/g,' ');b.onclick=()=>cmd('pose '+p);$('poses').append(b)}
for(const j of info.joints){const d=document.createElement('div');d.className='t';const v=document.createElement('span'),m=document.createElement('button'),p=document.createElement('button');m.textContent='-';p.textContent='+';
const set=k=>{j[1]=Math.round((j[1]+k)*10)/10;v.textContent=j[0]+' '+j[1]+'\u00b0';if(k)cmd(`trim ${j[0]} ${j[1]}`)};m.onclick=()=>set(-1);p.onclick=()=>set(1);set(0);d.append(m,v,p);$('tr').append(d)}})</script>)HTML";
