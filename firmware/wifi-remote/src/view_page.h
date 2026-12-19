// http://<car>/view : live top-down LiDAR view in the browser (no install).
// Connects to the WebSocket on port 81 of the same host; same message format
// as pc/lidar_view.py (see packScan in lidar.h).
#pragma once
const char VIEW_PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>雷达俯视图</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
#st{padding:8px;font-size:15px}canvas{display:block;margin:0 auto;background:#111;touch-action:none}
.b{display:inline-block;margin:0 4px 8px;padding:6px 14px;border-radius:8px;background:#333;color:#fff;border:0;font-size:15px}</style></head><body>
<div id="st">连接中…</div>
<div><button class="b" id="zi">放大</button><button class="b" id="zo">缩小</button><span id="rg"></span></div>
<canvas id="c"></canvas>
<script>
const c=document.getElementById('c'),g=c.getContext('2d'),st=document.getElementById('st');
let range=4,pts=null,info='',last=0,turns=0,hz=0,t0=Date.now();
function size(){const s=Math.min(innerWidth,innerHeight-90);c.width=c.height=s*devicePixelRatio;c.style.width=c.style.height=s+'px';}
addEventListener('resize',size);size();
zi.onclick=()=>{range=Math.max(1,range-1)};zo.onclick=()=>{range=Math.min(12,range+1)};
function draw(){
  const W=c.width,s=W/2/range;g.clearRect(0,0,W,W);
  g.strokeStyle='#333';g.lineWidth=1;
  for(let r=1;r<=range;r++){g.beginPath();g.arc(W/2,W/2,r*s,0,7);g.stroke();}
  g.fillStyle='#666';g.font=(11*devicePixelRatio)+'px sans-serif';
  for(let r=1;r<=range;r++)g.fillText(r+'m',W/2+3,W/2-r*s-3);
  if(pts){const v=new DataView(pts.buffer,pts.byteOffset);
    for(let i=0;i<pts.byteLength;i+=5){const a=v.getUint16(i,true)/100*Math.PI/180,d=v.getUint16(i+2,true)/1000,it=pts[i+4];
      g.fillStyle='hsl('+(30+it/255*30)+',100%,'+(40+it/255*25)+'%)';
      g.fillRect(W/2+d*Math.sin(a)*s-2,W/2-d*Math.cos(a)*s-2,4,4);}}
  g.fillStyle='#4c8';g.beginPath();g.moveTo(W/2,W/2-12*devicePixelRatio);g.lineTo(W/2-8*devicePixelRatio,W/2+8*devicePixelRatio);g.lineTo(W/2+8*devicePixelRatio,W/2+8*devicePixelRatio);g.fill();
  rg.textContent=' 范围 ±'+range+' 米';
  if(Date.now()-t0>1000){hz=turns*1000/(Date.now()-t0);turns=0;t0=Date.now();}
  if(ws&&ws.readyState==1)st.textContent=last&&Date.now()-last<1500?info+'  '+hz.toFixed(1)+' 圈/秒':'已连上小车，但小车没收到雷达数据（检查雷达接线）';
  requestAnimationFrame(draw);}
let ws=null;
function connect(){ws=new WebSocket('ws://'+location.hostname+':81/');ws.binaryType='arraybuffer';
  ws.onmessage=e=>{const b=new Uint8Array(e.data);if(b.length<10||b[0]!=76||b[1]!=68)return;
    const v=new DataView(e.data),n=v.getUint16(8,true);pts=b.subarray(10,10+n*5);
    info=n+' 个点  转速 '+(v.getUint16(6,true)/360).toFixed(1)+' Hz';last=Date.now();turns++;};
  ws.onclose=()=>{st.textContent='连不上小车，重连中…';setTimeout(connect,1000);};}
connect();draw();
</script></body></html>)HTML";
