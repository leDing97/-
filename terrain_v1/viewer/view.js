"use strict";
const $ = id => document.getElementById(id);
const canvas = document.querySelector("canvas"), ctx = canvas.getContext("2d");
const colors = ["#475668", "#46c6ac", "#f7bb53", "#f16769"];
const names = ["未知", "平缓候选", "谨慎", "阻断"];
const sourceColors = [colors[0], "#739ff1", "#c596ef", "#51e2cc"];
const sources = ["无", "雷达", "深度", "双源"];
let frame, layer = 0, paused = false, state = "waiting", selection;
let azimuth = .62, pitch = .73, zoom = 1, drag, hit = [];
const clip = (n, low, high) => Math.max(low, Math.min(n, high));
const swatch = (color, text) => `<span><i style="background:${color}"></i>${text}</span>`;
const row = (text, value) => `<div class="row"><span>${text}</span><b>${value}</b></div>`;
const heightColor = z => `hsl(${228-clip((z+.5)/1.5,0,1)*193} 66% 60%)`;

function updateStatus() {
  const labels = {waiting:"等待数据", running:"更新中", stale:"数据超时",
    ended:"回放结束", error:"输入异常", offline:"连接中断"};
  const text = frame && !frame.pose ? "位姿失效" : labels[state];
  $("status").textContent = paused ? "已暂停" : text;
  $("status").dataset.ok = !paused && state === "running" && !!frame?.pose;
  $("warning").hidden = !paused && state === "running" && !!frame?.pose;
  $("warning").textContent = paused ? "显示已冻结，恢复后跳至最新帧" :
    text + (frame?.pose ? " · 仅显示最后快照" : "");
}

function inspect() {
  const {n, origin:[ox,oy], resolution:d, base} = frame;
  const [x,y] = selection ?? [Math.floor(base[0]/d), Math.floor(base[1]/d)];
  $("xy").textContent = `${((x+.5)*d).toFixed(2)}, ${((y+.5)*d).toFixed(2)} m`;
  const local = x>=ox && x<ox+n && y>=oy && y<oy+n;
  const c = local && frame.cells.find(c => c[0] === x-ox + n*(y-oy));
  if (!c) {
    $("probe").textContent = local ? "无有效观测" : "已离开窗口";
    return;
  }
  const [,risk,mask,height,span,slope,rough,step,age,fit] = c;
  $("probe").innerHTML = row("判定", swatch(colors[risk], names[risk])) +
    row("高程", `${height.toFixed(3)} m`) + row("垂直跨度", `${(span*100).toFixed(1)} cm`) +
    row("坡度", fit ? `${slope.toFixed(1)}°` : "—") +
    row("粗糙度", fit ? `${(rough*100).toFixed(1)} cm` : "—") +
    row("相邻高差", `${(step*100).toFixed(1)} cm`) +
    row("来源 / 最大龄期", `${sources[mask]} · ${age} ms`);
}

function metrics() {
  const {cells, demo, n, resolution:d, depth, ms} = frame;
  $("mode").textContent = demo ? "合成演示" : "配准输入";
  const counts = [n*n-cells.length,0,0,0];
  for (const c of cells) counts[c[1]]++;
  $("coverage").textContent = (100*cells.length/n/n).toFixed(1)+"%";
  const order = [1,2,3,0];
  $("bar").innerHTML = order.map(i =>
    `<div style="background:${colors[i]};width:${100*counts[i]/n/n}%"></div>`).join("");
  $("counts").innerHTML = order.map(i =>
    row(swatch(colors[i],names[i]), `${(counts[i]*d*d).toFixed(2)} m²`)).join("");
  $("stamp").textContent = `${ms} ms`;
  $("inputs").innerHTML = row("窗口 / 分辨率", `${(n*d).toFixed(1)} m · ${d*100} cm`) +
    row("雷达观测", frame.lidar ? "已接收" : "无新点") +
    row("深度配对", depth ? "已融合" : "未融合");
  inspect();
}

function draw() {
  if (!frame) return;
  const {width:w,height:h} = canvas.getBoundingClientRect();
  const ratio = Math.min(2,devicePixelRatio);
  canvas.width = Math.round(w*ratio);
  canvas.height = Math.round(h*ratio);
  ctx.scale(ratio,ratio);
  const {n,resolution:d,origin:[ox,oy],base} = frame;
  const ca=Math.cos(azimuth), sa=Math.sin(azimuth), cp=Math.cos(pitch), sp=Math.sin(pitch);
  const scale = Math.min(w*.87, (h-108)/Math.max(.65,sp)) / (n*d) * zoom;
  const project = (x,y,z) => [w/2+scale*(ca*x-sa*y), h*.54-scale*((sa*x+ca*y)*sp+z*cp)];
  function path(points, fill, line) {
    ctx.beginPath();
    for (const p of points) ctx.lineTo(...p);
    if (fill) {ctx.closePath(); ctx.fillStyle=fill; ctx.fill();}
    if (line) {ctx.strokeStyle=line; ctx.stroke();}
  }
  const midX=(ox+n/2)*d, midY=(oy+n/2)*d;
  const bx=base[0]-midX, by=base[1]-midY;
  const floor=base[2]-.5;
  const grids = Math.ceil(n*d/2);
  ctx.lineWidth = 1;
  for (let i=-grids; i<=grids; ++i) {
    path([project(i,-grids,floor), project(i,grids,floor)], null, "#334250");
    path([project(-grids,i,floor), project(grids,i,floor)], null, "#334250");
  }
  ctx.font="12px monospace";
  ctx.fillStyle="#a3b4c5";
  ctx.fillText("+X", ...project(grids,0,floor));
  ctx.fillText("+Y", ...project(0,grids,floor));
  const tiles = frame.cells.map(c => {
    const x=c[0]%n, y=Math.floor(c[0]/n);
    return {c,x,y,depth:sa*x+ca*y};
  }).sort((a,b) => b.depth-a.depth);
  hit = [];
  let ring;
  for (const {c,x,y} of tiles) {
    const px=(x-n/2)*d, py=(y-n/2)*d, z=c[3]+c[4];
    const corners=[[px,py],[px+d,py],[px+d,py+d],[px,py+d]];
    const top=corners.map(([x,y]) => project(x,y,z));
    const gx=ox+x, gy=oy+y;
    const color = layer===0 ? colors[c[1]] : layer===1 ? heightColor(z-floor) : sourceColors[c[2]];
    if (cp>.01 && z>floor+.015) {
      for (const [a,b] of [sa>=0 ? [0,3] : [1,2], ca>=0 ? [0,1] : [3,2]]) {
        const side=[top[a],top[b],project(...corners[b],floor),project(...corners[a],floor)];
        path(side,color);
        path(side,"#08182691");
        hit.push({face:side,gx,gy});
      }
    }
    ctx.lineWidth=.55;
    path(top,color,"#101f3266");
    hit.push({face:top,gx,gy});
    if (selection && gx===selection[0] && gy===selection[1]) ring=top;
  }
  ctx.lineWidth=2;
  if (ring) path(ring,"#ffffff50","white");
  if (frame.pose) {
    const heading=base[3], cos=Math.cos(heading), sin=Math.sin(heading);
    const pos=(x,y) => project(bx+x*cos-y*sin, by+x*sin+y*cos, base[2]);
    path([project(bx,by,floor),pos(0,0)],null,"#ffffff99");
    path([pos(.23,0),pos(-.16,.15),pos(-.08,0),pos(-.16,-.15)],"#f5ffff","#0c2037");
    ctx.fillStyle="#fff";
    const [X,Y]=pos(0,0);
    ctx.fillText("BASE", X-14,Y-18);
  }
  ctx.fillStyle="#abc3d4";
  ctx.fillRect(22,h-60,scale,2);
  ctx.fillText("1 m",22,h-68);
}

function chooseLayer(i) {
  layer=i;
  [...$("layers").children].forEach((b,j) => b.setAttribute("aria-pressed",String(i===j)));
  const labels = [names,["−0.5 m","0 m","+0.5 m","+1 m"],sources][i];
  const palette = [colors,[-.5,0,.5,1].map(heightColor),sourceColors][i];
  $("legend").innerHTML = (i===1 ? "顶面相对参考平面" : "") +
    labels.map((label,j) => swatch(palette[j],label)).join("");
  draw();
}
[...$("layers").children].forEach((b,i) => b.onclick=() => chooseLayer(i));
$("top").onclick=() => { pitch=Math.PI/2; azimuth=0; draw(); };
$("reset").onclick=() => {
  pitch=.73; azimuth=.62; zoom=1; selection=null;
  if (frame) inspect();
  draw();
};
$("pause").onclick=() => {
  paused=!paused;
  $("pause").textContent=paused ? "▶　恢复显示" : "Ⅱ　暂停显示";
  updateStatus();
};
canvas.onpointerdown=e => {
  canvas.setPointerCapture(e.pointerId);
  drag={x:e.clientX,y:e.clientY,azimuth,pitch,moved:false};
};
canvas.onpointermove=e => {
  if (!drag) return;
  const dx=e.clientX-drag.x, dy=e.clientY-drag.y;
  if (Math.hypot(dx,dy)<4 && !drag.moved) return;
  drag.moved=true;
  azimuth=drag.azimuth+dx*.008;
  pitch=clip(drag.pitch+dy*.007,.23,Math.PI/2);
  draw();
};
canvas.onpointercancel=() => {drag=null;};
canvas.onpointerup=e => {
  if (drag && !drag.moved && frame) {
    const bounds=canvas.getBoundingClientRect();
    const X=e.clientX-bounds.left,Y=e.clientY-bounds.top;
    for (let i=hit.length-1;i>=0;--i) {
      const {face,gx,gy}=hit[i];
      // Hit-test in reverse paint order. Side faces can have either winding.
      const polygon = new Path2D();
      for (const [x,y] of face) polygon.lineTo(x,y);
      polygon.closePath();
      const ratio = Math.min(2,devicePixelRatio);
      if (ctx.isPointInPath(polygon,X*ratio,Y*ratio)) {
        selection=[gx,gy]; inspect(); draw(); break;
      }
    }
  }
  drag=null;
};
canvas.onwheel=e => {e.preventDefault(); zoom=clip(zoom*Math.exp(-e.deltaY*.001),.4,3); draw();};
new ResizeObserver(draw).observe(canvas);
chooseLayer(0);
async function refresh() {
  try {
    if (paused) return;
    const res=await fetch("/frame",{signal:AbortSignal.timeout(1000)});
    if (!res.ok) throw new Error(res.status);
    const next=await res.json();
    if (paused) return;
    state=res.headers.get("X-Stream");
    if (next && next.ms!==frame?.ms) {
      frame=next; metrics(); draw();
    }
  } catch {
    state="offline";
  } finally {
    updateStatus();
    setTimeout(refresh,100);
  }
}
refresh();
