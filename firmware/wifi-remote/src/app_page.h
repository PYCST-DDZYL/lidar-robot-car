// Main page: LiDAR view as background + driving + "keep straight" (served at / and /view).
// Talks to the car over the WebSocket on port 81:
//   car -> page: binary LiDAR turns (packScan in lidar.h), JSON status {"t":"st",...}
//   page -> car: "cmd <f|b|l|r|s> <speed>", "hold <0|1>"
#pragma once
const char APP_PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes"><meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-title" content="雷达小车"><meta name="theme-color" content="#07090d">
<title>雷达小车</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;height:100%;overflow:hidden;background:#07090d;color:#e8edf3;font-family:system-ui,-apple-system,"PingFang SC","Microsoft YaHei",sans-serif;user-select:none;-webkit-user-select:none}
#cv{position:fixed;inset:0;width:100%;height:100%;touch-action:none}
.glass{background:rgba(14,18,26,.62);backdrop-filter:blur(10px);-webkit-backdrop-filter:blur(10px);border:1px solid rgba(255,255,255,.08);border-radius:16px}
#hud{position:fixed;top:max(10px,env(safe-area-inset-top));left:10px;right:10px;display:flex;flex-direction:column;gap:8px;align-items:flex-start;pointer-events:none}
#top{display:flex;gap:10px;align-items:stretch;width:100%}
#top>*{pointer-events:auto}
#dev{flex:1;padding:8px 14px;display:flex;align-items:center;gap:14px;min-width:0}
#devnum{font-size:34px;font-weight:700;font-variant-numeric:tabular-nums;letter-spacing:-1px;min-width:3.6em}
#devlbl{font-size:12px;opacity:.6;line-height:1.3}
#spark{flex:1;height:44px;min-width:60px}
#holdbox{padding:8px 14px;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:4px;cursor:pointer}
#holdbox span{font-size:12px;opacity:.75}
.sw{width:54px;height:30px;border-radius:15px;background:#2a313d;position:relative;transition:.2s}
.sw::after{content:"";position:absolute;top:3px;left:3px;width:24px;height:24px;border-radius:50%;background:#cfd6df;transition:.2s}
.sw.on{background:#22c55e}.sw.on::after{left:27px;background:#fff}
#stat{font-size:12px;padding:6px 10px;opacity:.85}
#warn{align-self:center;padding:6px 14px;font-size:15px;font-weight:600;background:rgba(220,38,38,.85);border-radius:12px;display:none}
#pad{position:fixed;bottom:max(16px,env(safe-area-inset-bottom));left:50%;transform:translateX(-50%);display:grid;grid-template-columns:repeat(3,76px);grid-template-rows:repeat(3,76px);gap:8px}
#pad button{border:0;border-radius:18px;font-size:26px;font-weight:600;color:#fff;background:rgba(34,197,94,.28);backdrop-filter:blur(8px);-webkit-backdrop-filter:blur(8px);border:1px solid rgba(255,255,255,.12);touch-action:none;transition:background .1s}
#pad button.act{background:rgba(34,197,94,.85)}
#pad button.c{font-size:17px;background:rgba(34,197,94,.16)}#pad button.c.act{background:rgba(34,197,94,.85)}
#pad button.s{background:rgba(220,38,38,.35)}#pad button.s.act{background:rgba(220,38,38,.9)}
#gear{position:fixed;right:10px;bottom:max(16px,env(safe-area-inset-bottom));width:52px;height:52px;font-size:24px;border:0;color:#fff;cursor:pointer}
#zoom{position:fixed;left:10px;bottom:max(16px,env(safe-area-inset-bottom));display:flex;flex-direction:column;gap:8px}
#zoom button{width:52px;height:52px;font-size:24px;border:0;color:#fff}
#set{position:fixed;right:10px;bottom:calc(max(16px,env(safe-area-inset-bottom)) + 62px);width:min(320px,calc(100% - 20px));padding:14px 16px;display:none;font-size:14px}
#set label{display:block;margin:10px 0 4px;opacity:.8}#set input{width:100%}
#set small{opacity:.55;display:block;margin-top:2px}
#keys{position:fixed;right:72px;bottom:max(16px,env(safe-area-inset-bottom));font-size:12px;opacity:.5;padding:8px 10px}
@media (min-width:900px){#pad{left:auto;right:76px;transform:none;grid-template-columns:repeat(3,64px);grid-template-rows:repeat(3,64px)}#keys{right:300px}}
@media (max-width:899px){#keys{display:none}}
</style></head><body>
<canvas id="cv"></canvas>
<div id="hud"><div id="top">
 <div id="dev" class="glass"><div><div id="devnum">--</div><div id="devlbl">车头偏差<br><span id="devsub">按前进/后退开始</span></div></div><canvas id="spark"></canvas></div>
 <div id="holdbox" class="glass"><div id="sw" class="sw"></div><span>保持直行</span></div>
</div>
<div id="stat" class="glass">连接中…</div>
<div id="warn"></div></div>
<div id="pad"><button class="c" data-d="q">左前</button><button data-d="f">前</button><button class="c" data-d="e">右前</button><button data-d="l">左</button><button class="s" data-d="s">停</button><button data-d="r">右</button><button class="c" data-d="z">左后</button><button data-d="b">后</button><button class="c" data-d="c">右后</button></div>
<div id="zoom"><button class="glass" id="zi">＋</button><button class="glass" id="zo">－</button></div>
<div id="keys" class="glass">方向键 / WASD 开车，↑+← 左前 · 空格停</div>
<button id="gear" class="glass">⚙</button>
<div id="set" class="glass">
 <b>设置</b>
 <label>速度 <span id="spv"></span></label><input id="sp" type="range" min="120" max="255">
 <small>低于 180 容易走歪（慢的时候轮子没力）。</small>
 <label>直行校准 <span id="trv"></span></label><input id="tr" type="range" min="-30" max="30">
 <small>车往左偏 → 往右拖（右轮减速）；往右偏 → 往左拖。存在小车里。</small>
 <label>雷达 0° 方向 <span id="mtv"></span></label><input id="mt" type="range" min="-180" max="180" step="1">
 <small>雷达 0° 相对车头顺时针转了多少度。调到车头前方的东西显示在车头前面为止。</small>
 <label>雷达离车中心往前 <span id="ofv"></span></label><input id="of" type="range" min="-10" max="10" step="0.5">
 <button id="tst" style="margin-top:12px;width:100%;padding:12px;border-radius:12px;border:0;background:#2563eb;color:#fff;font-size:15px">自动测试（约 35 秒）</button>
 <small>车会自己来回动，测两个轮子的力气。放在地上，四周空出 1 米。按任何方向键或「停」马上停。</small>
</div>
<script>
const $=id=>document.getElementById(id);
const cv=$('cv'),g=cv.getContext('2d'),sk=$('spark'),sg=sk.getContext('2d');
// front = caster end (flat); the round end is at the back, wheels sit behind the middle
const CAR={w:.15,l:.21,wheelW:.025,wheelL:.065,wheelY:-.02,trackW:.19};
const LS=localStorage;
let range=+(LS.range||3),mount=+(LS.mount||0),offset=+(LS.offset||0);
let scan=null,scanT=0,spinHz=10,turns=0,hz=0,hzT=performance.now();
let st={hold:0,err:0,tracking:0,lidar:0,cmd:'s',ok:0,speed:150,trim:0,gaveUp:0,ms:0};
let errHist=[],ws=null,wsOk=false;
// ---------- settings ----------
function setLbl(){$('spv').textContent=$('sp').value;const t=+$('tr').value;$('trv').textContent=t==0?'0':t<0?t+'（左轮慢）':'+'+t+'（右轮慢）';
 $('mtv').textContent=mount+'°';$('ofv').textContent=offset+' cm';}
$('mt').value=mount;$('of').value=offset;
$('mt').oninput=e=>{mount=+e.target.value;LS.mount=mount;setLbl()};
$('of').oninput=e=>{offset=+e.target.value;LS.offset=offset;setLbl()};
$('sp').oninput=setLbl;$('tr').oninput=setLbl;
$('tr').onchange=()=>fetch('/trim?v='+$('tr').value).then(r=>r.text()).then(v=>{$('tr').value=v;setLbl()});
$('gear').onclick=()=>{const s=$('set');s.style.display=s.style.display=='block'?'none':'block'};
$('zi').onclick=()=>{range=Math.max(.5,range/1.4);LS.range=range};
$('zo').onclick=()=>{range=Math.min(12,range*1.4);LS.range=range};
cv.addEventListener('wheel',e=>{range=Math.min(12,Math.max(.5,range*(e.deltaY>0?1.15:1/1.15)));LS.range=range;e.preventDefault()},{passive:false});
let firstSt=true;
// ---------- connection ----------
function connect(){
 ws=new WebSocket('ws://'+location.hostname+':81/');ws.binaryType='arraybuffer';
 ws.onopen=()=>{wsOk=true};
 ws.onclose=()=>{wsOk=false;setTimeout(connect,1000)};
 ws.onmessage=e=>{
  if(typeof e.data=='string'){let m;try{m=JSON.parse(e.data)}catch(_){return}
   if(m.t=='st'){const wasGave=st.gaveUp,wasPull=st.pull,wasUp=st.up;st=m;
    if(firstSt){$('sp').value=m.speed;$('tr').value=m.trim;setLbl();firstSt=false}
    if(m.pull&&!wasPull)toast('车一直往'+(m.pull<0?'右':'左')+'拽，给满力也拉不直：先看万向轮有没有卡住，再看'+(m.pull<0?'右':'左')+'轮');
    if(m.rst=='brownout'&&(wasUp===undefined?m.up<30:m.up<wasUp))toast('刚才电压太低，车自己重启了：该换电池了');
    if(m.gaveUp&&!wasGave)toast('偏差超过 25°，这一下先不修了；松开再按会重新锁定');
    if((m.lidar||m.gyro)&&m.tracking&&(m.cmd=='f'||m.cmd=='b'))errHist.push([performance.now(),m.err,m.hold]);}
   if(m.t=='cal'&&tstT){toast('自动测试 '+(m.i+1)+' / '+m.n);if(m.i+1>=m.n)endTest('测试完成')}
   return}
  const b=new Uint8Array(e.data);if(b.length<10||b[0]!=76||b[1]!=68)return;
  const v=new DataView(e.data),n=v.getUint16(8,true),sp=v.getUint16(6,true);
  const pts=new Array(n);
  for(let i=0;i<n;i++){const o=10+i*5;pts[i]=[v.getUint16(o,true)/100,v.getUint16(o+2,true)/1000]}
  scan=pts;scanT=performance.now();if(sp>0)spinHz=sp/360;turns++;
 };
}
function send(m){if(wsOk)ws.send(m)}
$('holdbox').onclick=()=>send('hold '+(st.hold?0:1));
let toastT=0;function toast(t){const w=$('warn');w.textContent=t;w.style.display='block';toastT=performance.now()+4000}
// ---------- self-test: the car runs only while this keeps sending ----------
let tstT=null;
function endTest(t){if(!tstT)return;clearInterval(tstT);tstT=null;toast(t)}
$('tst').onclick=()=>{if(tstT){send('cmd s 0');endTest('测试已停');return}
 if(!wsOk){toast('还没连上小车');return}
 $('set').style.display='none';toast('自动测试开始，先静止 2 秒');send('selftest start');tstT=setInterval(()=>{if(!wsOk)return endTest('连接断了，测试已停');send('selftest')},150)};
// ---------- driving ----------
// Everything held at once (fingers on buttons, keys) is combined:
// forward + left = forward-left (q), back + right = back-right (c), etc.
const VEC={f:[1,0],b:[-1,0],l:[0,-1],r:[0,1],q:[1,-1],e:[1,1],z:[-1,-1],c:[-1,1]};
const held=new Map();let cur=null,rep=null;
function combine(){let fw=0,tu=0,stop=false;
 for(const d of held.values()){if(d=='s')stop=true;else{fw+=VEC[d][0];tu+=VEC[d][1]}}
 if(stop||(!fw&&!tu))return null;fw=Math.sign(fw);tu=Math.sign(tu);
 return fw>0?(tu<0?'q':tu>0?'e':'f'):fw<0?(tu<0?'z':tu>0?'c':'b'):(tu<0?'l':'r')}
function update(){const d=combine();if(tstT&&held.size){endTest('测试已停');send('cmd s 0')}
 document.querySelectorAll('#pad button').forEach(b=>b.classList.toggle('act',b.dataset.d==d||(!d&&[...held.values()].includes('s')&&b.dataset.d=='s')));
 if(d==cur)return;cur=d;clearInterval(rep);
 const go=()=>{wsOk?send('cmd '+cur+' '+$('sp').value):fetch('/cmd?d='+cur+'&s='+$('sp').value).catch(()=>{})};
 if(d){go();rep=setInterval(go,150)}else{wsOk?send('cmd s 0'):fetch('/cmd?d=s').catch(()=>{})}}
function releaseAll(){held.clear();if(tstT){send('cmd s 0');endTest('测试已停')}update()}
document.querySelectorAll('#pad button').forEach(b=>{
 b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);held.set('p'+e.pointerId,b.dataset.d);update()});
 ['pointerup','pointercancel'].forEach(ev=>b.addEventListener(ev,e=>{held.delete('p'+e.pointerId);update()}));});
document.getElementById('pad').addEventListener('contextmenu',e=>e.preventDefault());
const KEYS={ArrowUp:'f',KeyW:'f',ArrowDown:'b',KeyS:'b',ArrowLeft:'l',KeyA:'l',ArrowRight:'r',KeyD:'r',KeyQ:'q',KeyE:'e',KeyZ:'z',KeyC:'c'};
addEventListener('keydown',e=>{if(e.target.tagName=='INPUT')return;
 if(e.code=='Space'){e.preventDefault();releaseAll();return}
 const d=KEYS[e.code];if(!d)return;e.preventDefault();if(e.repeat)return;held.set(e.code,d);update()});
addEventListener('keyup',e=>{if(KEYS[e.code]){held.delete(e.code);update()}});
addEventListener('blur',releaseAll);
document.addEventListener('visibilitychange',()=>{if(document.hidden)releaseAll()});
// ---------- drawing helpers ----------
const DIRS=['前方','右前方','右侧','右后方','后方','左后方','左侧','左前方'];
function distColor(d,a){ // near red -> orange -> yellow -> teal -> blue
 const k=Math.min(1,Math.max(0,(d-.15)/2.6)),h=0+k*215;return 'hsla('+h+',95%,'+(58-k*8)+'%,'+a+')'}
function carDist(x,y){const hx=CAR.trackW/2,hy=CAR.l/2,dx=Math.max(Math.abs(x)-hx,0),dy=Math.max(Math.abs(y)-hy,0);
 return {d:Math.hypot(dx,dy),px:Math.max(-hx,Math.min(hx,x)),py:Math.max(-hy,Math.min(hy,y))}}
function resize(){const r=devicePixelRatio||1;cv.width=innerWidth*r;cv.height=innerHeight*r;sk.width=sk.clientWidth*r;sk.height=sk.clientHeight*r}
addEventListener('resize',resize);resize();
function roundRect(x,y,w,h,r){g.beginPath();g.moveTo(x+r,y);g.arcTo(x+w,y,x+w,y+h,r);g.arcTo(x+w,y+h,x,y+h,r);g.arcTo(x,y+h,x,y,r);g.arcTo(x,y,x+w,y,r);g.closePath()}
// ---------- main draw ----------
function frame(now){
 const W=cv.width,H=cv.height,R=devicePixelRatio||1;
 const tall=H>W*1.3,cx=W/2,cy=H*(tall?0.42:0.56),s=Math.min(W,H*(tall?0.7:0.9))/2/range; // px per meter
 g.setTransform(1,0,0,1,0,0);
 const bg=g.createRadialGradient(cx,cy,0,cx,cy,Math.max(W,H)*.7);bg.addColorStop(0,'#0d1420');bg.addColorStop(1,'#05070a');
 g.fillStyle=bg;g.fillRect(0,0,W,H);
 g.translate(cx,cy);
 // rings
 const step=range>6?2:range>2.5?1:.5;g.lineWidth=1*R;g.font=(11*R)+'px system-ui';g.textAlign='left';
 for(let r=step;r<=range*1.6;r+=step){g.strokeStyle='rgba(120,150,190,.10)';g.beginPath();g.arc(0,0,r*s,0,7);g.stroke();
  g.fillStyle='rgba(150,170,200,.35)';g.fillText((r<1?r*100+'cm':r+'m'),4*R,-r*s-4*R)}
 // points in car frame (x right, y forward), meters
 const live=scan&&now-scanT<1500;
 let P=[];
 if(live){const m=mount*Math.PI/180;
  for(const [a,d] of scan){const A=a*Math.PI/180+m;P.push({x:d*Math.sin(A),y:d*Math.cos(A)+offset/100,a:(a+mount+720)%360,d})}}
 const X=p=>p.x*s,Y=p=>-p.y*s;
 // free space: lit polygon, gaps fall back to the center (unknown stays dark)
 if(P.length>3){
  const grad=g.createRadialGradient(0,0,0,0,0,range*s*1.2);grad.addColorStop(0,'rgba(45,212,191,.30)');grad.addColorStop(.6,'rgba(45,140,191,.14)');grad.addColorStop(1,'rgba(45,100,191,.05)');
  g.fillStyle=grad;g.beginPath();g.moveTo(0,0);
  for(let i=0;i<P.length;i++){const p=P[i],q=P[(i+P.length-1)%P.length];let gap=(p.a-q.a+360)%360;
   if(gap>4&&i>0){g.lineTo(X(q),Y(q));g.lineTo(0,0)}g.lineTo(X(p),Y(p))}
  g.closePath();g.fill();}
 // sweep with afterglow
 const sweep=live?((now-scanT)/1000*spinHz*360+mount)%360:null;
 if(live){const sa=sweep*Math.PI/180-Math.PI/2;
  if(g.createConicGradient){const cg=g.createConicGradient(sa-Math.PI/3,0,0);cg.addColorStop(0,'rgba(45,212,191,0)');cg.addColorStop(1/6,'rgba(45,212,191,.16)');cg.addColorStop(1/6+.001,'rgba(0,0,0,0)');cg.addColorStop(1,'rgba(0,0,0,0)');
   g.fillStyle=cg;g.beginPath();g.arc(0,0,range*s*1.6,0,7);g.fill()}
  g.strokeStyle='rgba(94,234,212,.55)';g.lineWidth=1.5*R;g.beginPath();g.moveTo(0,0);g.lineTo(Math.cos(sa)*range*s*1.6,Math.sin(sa)*range*s*1.6);g.stroke();}
 // walls: connect neighbours, color by distance, brighten just after the sweep
 g.lineCap='round';
 for(let i=0;i<P.length;i++){const p=P[i],q=P[(i+1)%P.length];
  const age=sweep==null?1:((sweep-p.a+360)%360)/360,glow=.55+.45*Math.exp(-age*5);
  const gap=Math.hypot(p.x-q.x,p.y-q.y);
  if(gap<.10+.05*p.d){g.strokeStyle=distColor((p.d+q.d)/2,glow);g.lineWidth=(2.6+2*Math.exp(-age*5))*R;g.beginPath();g.moveTo(X(p),Y(p));g.lineTo(X(q),Y(q));g.stroke()}
  g.fillStyle=distColor(p.d,glow);g.beginPath();g.arc(X(p),Y(p),(1.6+1.6*Math.exp(-age*5))*R,0,7);g.fill()}
 // locked target direction
 if(st.tracking&&(st.cmd=='f'||st.cmd=='b')&&(st.lidar||st.gyro)){
  // err = heading - target, CCW +: the target lies err deg clockwise of the nose (screen angle +err)
  const e=st.err*Math.PI/180,L=range*s*1.5,dir=st.cmd=='b'?-1:1;
  g.setLineDash([8*R,8*R]);g.strokeStyle='rgba(255,255,255,.45)';g.lineWidth=1.5*R;g.beginPath();g.moveTo(0,0);g.lineTo(Math.sin(e)*L*dir,-Math.cos(e)*L*dir);g.stroke();g.setLineDash([]);
  g.fillStyle='rgba(255,255,255,.6)';g.font=(12*R)+'px system-ui';g.fillText('锁定方向',Math.sin(e)*range*s*.55*dir+6*R,-Math.cos(e)*range*s*.55*dir)}
 // nearest obstacle
 let near=null;for(const p of P){const c=carDist(p.x,p.y);if(c.d>0.005&&(!near||c.d<near.c.d))near={p,c}}
 if(near){const p=near.p,c=near.c,close=c.d<.30,pulse=.5+.5*Math.sin(now/120);
  if(close){const a=Math.atan2(p.x,p.y),r0=CAR.l*s*.7,r1=Math.max(r0+30*R,(c.d+.25)*s);
   const wg=g.createRadialGradient(0,0,r0,0,0,r1);wg.addColorStop(0,'rgba(239,68,68,'+(.35+.3*pulse)+')');wg.addColorStop(1,'rgba(239,68,68,0)');
   g.fillStyle=wg;g.beginPath();g.moveTo(0,0);g.arc(0,0,r1,a-Math.PI/2-.35,a-Math.PI/2+.35);g.closePath();g.fill()}
  g.setLineDash([4*R,4*R]);g.strokeStyle=close?'rgba(248,113,113,.95)':'rgba(255,255,255,.6)';g.lineWidth=1.5*R;
  g.beginPath();g.moveTo(c.px*s,-c.py*s);g.lineTo(X(p),Y(p));g.stroke();g.setLineDash([]);
  const lbl=c.d<1?Math.round(c.d*100)+' cm':c.d.toFixed(2)+' m',mx=(c.px*s+X(p))/2,my=(-c.py*s+Y(p))/2;
  g.font='600 '+(13*R)+'px system-ui';const tw=g.measureText(lbl).width;
  g.fillStyle=close?'rgba(220,38,38,.92)':'rgba(15,20,28,.85)';roundRect(mx-tw/2-6*R,my-10*R,tw+12*R,20*R,8*R);g.fill();
  g.fillStyle='#fff';g.textAlign='center';g.fillText(lbl,mx,my+4.5*R);g.textAlign='left';
  const w=$('warn');if(close){const a=(Math.atan2(p.x,p.y)*180/Math.PI+360+22.5)%360;w.textContent=DIRS[Math.floor(a/45)]+' 很近：'+lbl;w.style.display='block';toastT=0}
  else if(now>toastT)w.style.display='none'}
 else if(now>toastT)$('warn').style.display='none';
 // the car, true size
 const cw=CAR.w*s,cl=CAR.l*s;
 g.shadowColor='rgba(34,197,94,.6)';g.shadowBlur=14*R;
 g.fillStyle='rgba(34,197,94,.22)';g.strokeStyle='#4ade80';g.lineWidth=2*R;
 g.beginPath();g.moveTo(-cw/2,-cl/2);g.lineTo(-cw/2,cl/2-cw*.35);g.quadraticCurveTo(0,cl/2+cw*.25,cw/2,cl/2-cw*.35);g.lineTo(cw/2,-cl/2);g.closePath();g.fill();g.stroke();
 g.shadowBlur=0;g.fillStyle='#1f2937';g.strokeStyle='#9ca3af';g.lineWidth=1*R;
 for(const sx of[-1,1]){roundRect(sx*CAR.trackW/2*s-CAR.wheelW*s/2,-(CAR.wheelY+CAR.wheelL/2)*s,CAR.wheelW*s,CAR.wheelL*s,2*R);g.fill();g.stroke()}
 g.fillStyle='#4ade80';g.beginPath();g.moveTo(0,-cl/2-6*R);g.lineTo(-6*R,-cl/2+4*R);g.lineTo(6*R,-cl/2+4*R);g.fill();
 g.fillStyle='rgba(255,255,255,.9)';g.beginPath();g.arc(0,-offset/100*s,3*R,0,7);g.fill();
 // ---------- HUD ----------
 if(now-hzT>1000){hz=turns*1000/(now-hzT);turns=0;hzT=now}
 let t;
 if(!wsOk)t='连不上小车，重连中…';
 else if(!st.lidar)t='已连上小车 · 雷达没数据'+(st.gyro?' · 方向用陀螺仪':'（检查雷达接线）');
 else t='雷达 '+hz.toFixed(1)+' 圈/秒 · '+(scan?scan.length:0)+' 点 · 匹配 '+(st.ok?st.ms.toFixed(0)+' ms':'失败')+' · 速度 '+st.speed+' · 方向：'+(st.gyro?'陀螺仪':'雷达');
 $('stat').textContent=t;
 $('sw').classList.toggle('on',!!st.hold);
 const active=st.tracking&&(st.cmd=='f'||st.cmd=='b')&&(st.lidar||st.gyro);
 const dn=$('devnum');
 if(active||errHist.length&&now-errHist[errHist.length-1][0]<3000){const e=active?st.err:errHist[errHist.length-1][1],ae=Math.abs(e);
  dn.textContent=(e>0?'+':e<0?'−':'')+ae.toFixed(1)+'°';dn.style.color=ae<2?'#4ade80':ae<5?'#facc15':'#f87171';
  const la=active?st.lat||0:0,lc=Math.round(Math.abs(la)*100);
  $('devsub').textContent=(ae<.3?'正':e>0?'车头偏左':'车头偏右')+(lc>=1?' · 车身'+(la>0?'偏左 ':'偏右 ')+lc+' cm':'')}
 else{dn.textContent='--';dn.style.color='#9ca3af';$('devsub').textContent=(st.lidar||st.gyro)?'按前进/后退开始':'没有雷达数据'}
 if(st.rst=='brownout'&&st.up<120&&wsOk&&now>toastT){const w=$('warn');w.textContent='小车刚才因为电压不够重启了（共 '+st.bo+' 次）：电池快没电或 5V 供电不够';w.style.display='block'}
 else if(st.hold&&!st.lidar&&!st.gyro&&wsOk&&now>toastT){const w=$('warn');w.textContent='没有雷达数据，保持直行现在不起作用';w.style.display='block'}
 drawSpark(now);
 requestAnimationFrame(frame)}
function drawSpark(now){
 const W=sk.width,H=sk.height,R=devicePixelRatio||1,span=10000;sg.clearRect(0,0,W,H);
 errHist=errHist.filter(p=>now-p[0]<span);
 const mx=Math.max(5,...errHist.map(p=>Math.abs(p[1])));
 sg.strokeStyle='rgba(255,255,255,.15)';sg.lineWidth=1;sg.beginPath();sg.moveTo(0,H/2);sg.lineTo(W,H/2);sg.stroke();
 sg.fillStyle='rgba(255,255,255,.35)';sg.font=(9*R)+'px system-ui';sg.fillText('±'+mx.toFixed(0)+'° · 10 秒',3*R,10*R);
 if(errHist.length<2)return;
 sg.lineWidth=2*R;
 for(let i=1;i<errHist.length;i++){const a=errHist[i-1],b=errHist[i];if(b[0]-a[0]>400)continue;
  sg.strokeStyle=b[2]?'#4ade80':'#f59e0b';sg.beginPath();
  sg.moveTo(W*(1-(now-a[0])/span),H/2-a[1]/mx*H/2*.9);sg.lineTo(W*(1-(now-b[0])/span),H/2-b[1]/mx*H/2*.9);sg.stroke()}}
setLbl();connect();requestAnimationFrame(frame);
</script></body></html>)HTML";
