const $ = id => document.getElementById(id);
const icons = {
  play:'<path d="M6 4L20 12 6 20Z" fill="currentColor"/>',
  pause:'<path d="M7 5V19M17 5V19" stroke-width="4"/>',
  next:'<path d="M18 5V19M6 6L14 12 6 18Z"/>',
  prev:'<path d="M6 5V19M18 6L10 12 18 18Z"/>',
  plus:'<path d="M4 12H20M12 4V20"/>', minus:'<path d="M4 12H20"/>',
  reset:'<path d="M4 4V10H10M4 10A8.5 8.5 0 1 1 5 17"/>',
  fit:'<path d="M4 9V4H9M15 4H20V9M20 15V20H15M9 20H4V15"/>',
  target:'<circle cx="12" cy="12" r="7"/><path d="M12 2V6M12 18V22M2 12H6M18 12H22"/><circle cx="12" cy="12" r="1"/>',
  layers:'<path d="M2 8L12 3 22 8 12 13Z M2 12L12 17 22 12 M2 16L12 21 22 16"/>',
  info:'<circle cx="12" cy="12" r="9"/><path d="M12 11V16M12 7V7.5"/>',
  close:'<path d="M5 5L19 19M19 5L5 19"/>'
};
function icon(k) {
  return '<svg aria-hidden="true" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.9" stroke-linecap="round" stroke-linejoin="round">'+icons[k]+'</svg>';
}
for(const button of document.querySelectorAll('button[data-icon]')){
  button.insertAdjacentHTML('afterbegin',icon(button.dataset.icon));
  if(button.title) button.setAttribute('aria-label', button.title);
}
function info(){ stop(); $('notes').showModal(); }
$('info').onclick = $('notice').onclick = info;
$('close').onclick = () => $('notes').close();
$('notes').onclick = e => { if(e.target === $('notes')) $('notes').close(); };
for(const [name,sum] of Object.entries(META.proofs)){
  $('digests').insertAdjacentHTML('beforeend','<dt>'+name+'</dt><dd>'+sum+'</dd>');
}

async function unpack(data,i){
  const a = Uint8Array.from(atob(data), c => c.charCodeAt(0));
  const sum = await crypto.subtle.digest('SHA-256',a);
  if(Array.from(new Uint8Array(sum),v=>v.toString(16).padStart(2,'0')).join('') !== META.blocks[i]){
    throw Error('Empreinte invalide pour le bloc '+(i+1));
  }
  const bytes = new Blob([a]).stream().pipeThrough(new DecompressionStream('gzip'));
  return new Response(bytes).json();
}

let d, prior, plans, extra, frames, flight, geoms, terrain, route, samples;
const PI = Math.PI, TAU = 2*PI;
const min = Math.min, max = Math.max, abs = Math.abs, clamp = (x,lo,hi) => min(hi,max(lo,x));
const lerp = (a,b,f) => a+(b-a)*f;
const angle = (a,b,f) => a + f*Math.atan2(Math.sin(b-a), Math.cos(b-a));
const fmt = (x,n=1) => (abs(x) < .5*10**(-n) ? 0 : x).toFixed(n).replace('.',',');
const two = x => String(x).padStart(2,'0');
function time(t,digits=1){
  const q = 10**digits;
  const u = Math.round(t*q);
  return two(Math.floor(u/(60*q)))+':'+two(Math.floor(u/q)%60)+(digits ? ','+String(u%q).padStart(digits,'0') : '');
}
const pressed = (id,val) => $(id).setAttribute('aria-pressed',String(val));
const on = id => $(id).checked;
const dark='#0c2129', mint='#89eaca', paper='#f8f6ea', orange='#ff814b', gold='#ffdf4f', sky='#a5dcff';
const sans='Arial, sans-serif', mono='Consolas, "Liberation Mono", monospace';
const s = {
  t:0, run:false, rate:16, until:null, page:'steps', follow:false, auto:true, savedRate:16,
  w:0, h:0, sc:1, cx:21, cy:-7, zoom:1, px:1, buttons:[], selected:-1, event:-1
};
function prevIndex(rows,t){
  let a=0,b=rows.length;
  while(a<b) {
    const m=(a+b)>>1;
    if(rows[m][0]<=t) a=m+1; else b=m;
  }
  return a-1;
}
function sample(rows,t,yaw=-1){
  const i=max(0,prevIndex(rows,t)), a=rows[i], b=rows[min(rows.length-1,i+1)];
  const f=a===b?0:clamp((t-a[0])/(b[0]-a[0]),0,1);
  return [a.map((v,j)=> j===yaw ? angle(v,b[j],f) : lerp(v,b[j],f)),i,f];
}
function read(t) {
  const [pose,i,f] = sample(frames,t,4);
  const next = min(i+1,frames.length-1);
  const actors = d.actorXY[i].map((a,j)=>{
    const b=d.actorXY[next][j];
    return !a || !b ? a : a.map((v,k)=>lerp(v,b[k],f));
  });
  const a=extra.moving[i], b=extra.moving[next];
  const mov=a.map((v,j)=>j===5 ? angle(v,b[j],f) : lerp(v,b[j],f));
  let ball=mov.slice(0,3);
  const first=flight[0],last=flight.at(-1);
  if (t>=first[0] && t<=last[0]) ball=sample(flight,t)[0].slice(1);
  else if (t>=478.1 && t<first[0]) ball=a.slice(0,3);
  else if (t>last[0] && frames[i][0]<=last[0]) {
    ball=b.slice(0,3).map((v,j)=>lerp(last[j+1],v,(t-last[0])/(frames[next][0]-last[0])));
  }
  const plan=plans[prevIndex(plans,t)];
  const step = d.steps.find(e=>e.t>=t) || d.steps.at(-1);
  const hit = d.rebounds.findIndex(e=>t>=+e.interval_s[0].toFixed(8) && t<=+e.interval_s[1].toFixed(8));
  return {pose,i,actors,ball,step,hit,door:mov.slice(3),plan:plan && t-plan[0]<=.5 && plan[1].length>1 ? plan : null};
}

// Elevation is a render of the initial planner grid. The -1 m sentinel is not ground.
function makeTerrain(){
  const {nx:w,ny:h} = prior;
  const grid = new Int16Array(w*h);
  let k=0;
  for(const [n,v] of prior.height_mm){ grid.fill(v,k,k+n); k+=n; }
  if(k!==w*h) throw Error('Dimensions de carte invalides');
  const c=document.createElement('canvas');
  c.width=w;c.height=h;
  const ctx=c.getContext('2d'), pixels=ctx.createImageData(w,h);
  const relief=on('showHeight');
  const stops=[[30,53,60],[55,84,95],[96,127,123],[173,197,162]];
  for(let i=0;i<grid.length;i++){
    const x=i%w,y=Math.floor(i/w), z=grid[i], j=4*((h-1-y)*w+x);
    const data=pixels.data;
    if(z===-1000){
      const stripe=(x+y)%11===0?20:0;
      data.set([17+stripe,35+stripe,43+stripe,255],j);
      continue;
    }
    const a=clamp(3*(z+500)/2150,0,2.9999), q=Math.floor(a);
    const diff=n=>grid[n]===-1000?0:clamp(grid[n]-z||0,-90,90);
    const dx=diff(i+1)-diff(i-1), dy=diff(i+w)-diff(i-w);
    const boundary=n=>grid[n]>-1000 && Math.floor(grid[n]/125)!==Math.floor(z/125);
    const contour=boundary(i+1)||boundary(i+w);
    const light=clamp((dx-dy)*.38,-26,24) - (contour?17:0);
    for(let b=0;b<3;b++)data[j+b]=relief?lerp(stops[q][b],stops[q+1][b],a-q)+light:stops[1][b];
    data[j+3]=255;
  }
  ctx.putImageData(pixels,0,0);
  samples=grid;
  return c;
}
function hull(points){
  const p=points.sort((a,b)=>a[0]-b[0] || a[1]-b[1]);
  function side(list){
    const chain=[];
    for(const c of list){
      while(chain.length>=2){
        const [a,b]=chain.slice(-2);
        if((b[0]-a[0])*(c[1]-a[1])>(b[1]-a[1])*(c[0]-a[0]))break;
        chain.pop();
      }
      chain.push(c);
    }
    chain.pop();
    return chain;
  }
  return [...side(p),...side(p.reverse())];
}
function project(g){
  let [w,a,b,c] = g.quat || [1,0,0,0];
  if(!g.quat){
    const pitch=(g.pitch||0)/2, roll=(g.roll||0)/2;
    w=Math.cos(pitch)*Math.cos(roll);a=Math.cos(pitch)*Math.sin(roll);
    b=Math.sin(pitch)*Math.cos(roll);c=-Math.sin(pitch)*Math.sin(roll);
  }
  const [X,Y]=g.pos, [u,v,l]=g.size;
  const xy=(x,y,z)=>[X+(1-2*(b*b+c*c))*x+2*(a*b-w*c)*y+2*(a*c+w*b)*z,
                      Y+2*(a*b+w*c)*x+(1-2*(a*a+c*c))*y+2*(b*c-w*a)*z];
  const pts=[];
  if(g.type==='box'){
    for(const x of [-u,u]) for(const y of [-v,v]) for(const z of [-l,l])pts.push(xy(x,y,z));
  }else if(g.type==='capsule' || g.type==='cylinder'){
    for(const z of [-v,v]) for(let i=0;i<24;i++){
      const x=u*Math.cos(TAU*i/24), y=u*Math.sin(TAU*i/24);
      const center=xy(0,0,z);
      pts.push(g.type==='capsule'?[center[0]+x,center[1]+y]:xy(x,y,z));
    }
  }
  const p=new Path2D();
  for(const [x,y] of hull(pts)) p.lineTo(x,y);
  p.closePath();
  return {path:p,x:X,y:Y,r:Math.hypot(...g.size),g};
}
function fixed(){
  const grounds=new Set(prior.ground);
  // Exclude overhanging roofs from this walking-level plan.
  const shapes=d.physicalGeoms.filter(g=>!g.dyn && (!grounds.has(g.name) || g.name==='ramp') &&
    (g.type!=='box'||g.pos[2]-g.size[2]<2.5)).map(project);
  const key=g=>g.name==='rail30'?5:g.mat==='facade'?0:g.name==='ramp'?1:2;
  shapes.sort((a,b)=>key(a.g)-key(b.g));
  return shapes;
}
function canvas(c){
  const px=min(2,window.devicePixelRatio || 1), w=c.clientWidth, h=c.clientHeight;
  if(c.width!==Math.round(w*px)||c.height!==Math.round(h*px)){
    c.width=Math.round(w*px);c.height=Math.round(h*px);
  }
  const ctx=c.getContext('2d');
  ctx.setTransform(px,0,0,px,0,0);
  ctx.clearRect(0,0,w,h);
  return [ctx,w,h,px];
}
const X=x=>(x-s.cx)*s.sc+s.w/2;
const Y=y=>(s.cy-y)*s.sc+s.mid;
const world=(x,y)=>[s.cx+(x-s.w/2)/s.sc,s.cy-(y-s.mid)/s.sc];
function coord(ctx){
  ctx.translate(X(0),Y(0));
  ctx.scale(s.sc,-s.sc);
}
function line(ctx,p,color,width,dash=[]){
  ctx.lineWidth=width;ctx.strokeStyle=color;ctx.setLineDash(dash);ctx.stroke(p);ctx.setLineDash([]);
}
function path(rows,j=0){
  const p=new Path2D();
  for(const q of rows) p.lineTo(q[j],q[j+1]);
  return p;
}
function circle(ctx,x,y,r,color,border=null,sw=1){
  ctx.beginPath();ctx.arc(x,y,r,0,TAU);ctx.fillStyle=color;ctx.fill();
  if(border){ctx.lineWidth=sw;ctx.strokeStyle=border;ctx.stroke();}
}
function label(ctx,text,x,y,size,color,align='left',bold=false){
  ctx.font=(bold?'bold ':'')+size+'px '+sans;
  ctx.textAlign=align;ctx.textBaseline='middle';
  ctx.lineWidth=3.5;ctx.strokeStyle='#0c2129bb';ctx.strokeText(text,x,y);
  ctx.fillStyle=color;ctx.fillText(text,x,y);
}
function drawBase(ctx){
  const k=s.sc;
  const [xmin,ymax]=world(0,0), [xmax,ymin]=world(s.w,s.h);
  ctx.fillStyle='#182f38';ctx.fillRect(0,0,s.w,s.h);
  ctx.save();coord(ctx);
  // World grid increases upward. Height raster is already flipped vertically.
  const [ox,oy]=prior.origin, width=prior.cell*prior.nx,height=prior.cell*prior.ny;
  ctx.save();ctx.scale(1,-1);ctx.imageSmoothingEnabled=false;
  ctx.drawImage(terrain,ox,-oy-height,width,height);ctx.restore();
  ctx.lineJoin='round';
  for(const {g,path:p,x,y,r} of geoms){
    if(x+r<xmin||x-r>xmax||y+r<ymin||y-r>ymax)continue;
    if(g.name==='ramp'){
      line(ctx,p,'#c7e2ca',1/k);continue;
    }
    const major=g.mat==='facade'||g.mat==='brick';
    ctx.fillStyle=g.name==='rail30'?'#ffde73':major?'#6e8994':g.mat==='carpaint'?'#96acb1':'#77949d';
    ctx.fill(p);
    if(major || r*k>6)line(ctx,p,major?'#9cb3ba':'#0d222b88',.8/k);
  }
  const space=k>38?1:k>17?5:10;
  const grid=new Path2D();
  for(let i=Math.ceil(xmin/space);i<=xmax/space;i++){
    grid.moveTo(i*space,ymin);grid.lineTo(i*space,ymax);
  }
  for(let i=Math.ceil(ymin/space);i<=ymax/space;i++){
    grid.moveTo(xmin,i*space);grid.lineTo(xmax,i*space);
  }
  line(ctx,grid,'#d7f0f01c',1/k);
  ctx.restore();
}
const tags=[
  [1,'Base',1,0],[17,'Marché',0,-1],[5,'Boulangerie',-1,0],
  [8,'Librairie',-1,0],[15,'Colline',0,-1],[11,'Bibliothèque',.25,1],
  [14,'Pont',.7,1],[2,'Passage',-1,0],[16,'Ponceau',1,0],
  [9,'Escaliers',-1,0],[3,'Traversée',-1,.85],[10,'Café',0,-1],
  [18,'Allée ouest',-1,0],[13,'Sortie arrière',0,-1]
];
function drawTags(ctx,m){
  s.buttons=[];
  if(!on('showTags') || s.page==='ball') return;
  const slim=s.w<550;
  const boxes=[[0,0,min(345,s.w-60),62],[s.w-65,0,65,247]];
  const near=([x,y,w,h])=> boxes.some(([a,b,c,d])=> x<a+c && x+w>a && y<b+d && y+h>b);
  // Leader lines point to destinations. Use just one name per shared position.
  const textSize=slim?12:s.w>1000?15:13;
  for(const [index,name,dx,dy] of tags) {
    const target=d.steps[index-1].target, x=X(target[0]),y=Y(target[1]);
    if(x<0||x>s.w||y<0||y>s.h)continue;
    ctx.font='bold '+textSize+'px '+sans;
    const w=ctx.measureText(name).width+14,h=textSize+11;
    const gap=s.zoom>1.3?27:slim?12:19;
    let u=x+dx*(gap+w*.5),v=y+dy*(gap+h*.5);
    u=clamp(u,w*.5+5,s.w-w*.5-5);v=clamp(v,20,s.h-53);
    const box=[u-w/2,v-h/2,w,h];
    if(near(box) || Math.hypot(u-x,v-y)<min(13,gap))continue;
    boxes.push(box);
    line(ctx,path([[x,y],[u,v]]),'#e7efe4bc',1);
    ctx.fillStyle='#0f242cdf';ctx.beginPath();ctx.roundRect(...box,4);ctx.fill();
    label(ctx,name,u,v+.5,textSize,paper,'center',true);
    s.buttons.push({box,index});
  }
}
function drawMoving(ctx,m){
  const k=s.sc, [t,x,y,z,yaw]=m.pose;
  ctx.save();coord(ctx);
  ctx.lineJoin='round';ctx.lineCap='round';
  // A simplified centre line anchored to the simulated door hinge.
  const [a,b,phi]=m.door;
  const door=path([[a,b],[a+.98*Math.cos(phi),b+.98*Math.sin(phi)]]);
  line(ctx,door,dark,max(.08,4/k));
  line(ctx,door,'#d3aeff',max(.045,2/k));
  if(on('showAll')){
    line(ctx,route,'#0b242baa',5.7/k);
    line(ctx,route,'#e1eeee',2.4/k);
  }
  const done=new Path2D();
  for(let i=0;i<=m.i;i++)done.lineTo(frames[i][1],frames[i][2]);
  done.lineTo(x,y);
  line(ctx,done,'#211d1ba3',6.7/k);
  line(ctx,done,orange,3.8/k);
  if(on('showPlan')&&m.plan){
    const proposal=path(m.plan[1]);
    line(ctx,proposal,dark,5/k,[5/k,7/k]);
    line(ctx,proposal,mint,2.7/k,[5/k,7/k]);
  }
  const launch = s.t>=flight[0][0] && s.t<=flight.at(-1)[0];
  if(launch||s.page==='ball'){
    const future=path(flight,1);
    line(ctx,future,'#132931aa',4/k);
    line(ctx,future,'#ecdb7e',1.8/k,[4/k,4/k]);
    if(s.t>=flight[0][0]){
      const traveled=path(flight.slice(0,prevIndex(flight,s.t)+1),1);
      if(launch)traveled.lineTo(m.ball[0],m.ball[1]);
      line(ctx,traveled,gold,2.6/k);
    }
  }
  ctx.restore();
  const used=new Set();
  for(const e of d.steps){
    if(used.has(String(e.target)))continue;
    used.add(String(e.target));
    const u=X(e.target[0]),v=Y(e.target[1]);
    circle(ctx,u,v,3.7,dark,paper,1.7);
  }
  drawTags(ctx,m);
  const car=m.actors[8];
  if(car){
    const w=max(9,k*1.8),h=max(19,k*4.4);
    ctx.save();ctx.translate(X(car[0]),Y(car[1]));
    ctx.fillStyle='#ffc2d1';ctx.strokeStyle=dark;ctx.lineWidth=1.6;
    ctx.beginPath();ctx.roundRect(-w/2,-h/2,w,h,w*.14);ctx.fill();ctx.stroke();
    ctx.fillStyle='#673e55';ctx.fillRect(-w*.37,-h*.29,w*.74,h*.17);ctx.fillRect(-w*.37,h*.17,w*.74,h*.12);
    ctx.restore();
  }
  const barrier=m.actors[9];
  if(barrier){
    const x0=X(barrier[0]), y0=Y(barrier[1]);
    const p=path([[x0,y0-k*1.5],[x0,y0+k*1.5]]);
    line(ctx,p,dark,max(8,.1*k+2));line(ctx,p,'#fff2e4',max(6,.1*k));line(ctx,p,'#fb6344',max(6,.1*k),[6,6]);
    if(s.zoom>1.2)label(ctx,'Allée fermée',x0,y0-1.5*k-14,13,paper,'center',true);
  }
  for(const a of m.actors.slice(0,8)){
    if(!a)continue;
    const r=clamp(k*.19,4,22),u=X(a[0]),v=Y(a[1]);
    circle(ctx,u,v,r,sky,dark,1.5);
    if(r>7)circle(ctx,u,v,r*.43,'#395e75');
  }
  if(m.actors[10])circle(ctx,X(m.actors[10][0]),Y(m.actors[10][1]),max(4,k*.055),'#eca0ee',dark,1.4);
  // The navigation marker conveys yaw, not a physical hull outline.
  const rx=X(x),ry=Y(y),r=clamp(.19*k,10.5,23);
  circle(ctx,rx,ry,r*1.65,'#fe80482c','#ff955f99',1);
  ctx.save();ctx.translate(rx,ry);ctx.rotate(-yaw);
  circle(ctx,0,0,r,orange,dark,2);
  const arrow=new Path2D();
  arrow.moveTo(1.38*r,0);arrow.lineTo(-.52*r,-.63*r);arrow.lineTo(-.29*r,0);arrow.lineTo(-.52*r,.63*r);arrow.closePath();
  ctx.fillStyle=dark;ctx.fill(arrow);line(ctx,arrow,paper,1.2);
  ctx.restore();
  if((launch||s.page==='ball')&&k>27){
    label(ctx,'Main courante',X(11.9),Y(4.86)-13,12,paper,'center',true);
    label(ctx,'Rampe · 8°',X(12.3),Y(2.6)+14,12,paper,'center',true);
    for(const [i,e] of d.rebounds.entries()){
      const [a,b]=e.centre_m;
      const u=X(a),v=Y(b);
      const selected=m.hit===i;
      circle(ctx,u,v,selected?18:4,'#10252ba1',gold,selected?2:1);
    }
  }
  const bx=X(m.ball[0]),by=Y(m.ball[1]);
  circle(ctx,bx,by,max(3.8,k*.10994),gold,dark,1.4);
  if(launch && k>25)label(ctx,'z '+fmt(m.ball[2],2)+' m',bx,by-max(20,k*.11+12),13,gold,'center',true);
}
function drawScale(ctx){
  const metres=[.1,.2,.5,1,2,5,10,20,50].filter(n=>n*s.sc<=(s.w<550?50:84)).at(-1)||.1;
  const len=metres*s.sc, left=s.w<550?13:$('measure').offsetLeft;
  const y=s.h-(s.w<550?32:38);
  line(ctx,path([[left,y-4],[left,y],[left+len,y],[left+len,y-4]]),paper,1.5);
  $('measure').textContent=String(metres).replace('.',',')+' m';
  s.scale={metres,pixels:len};
  if(s.w>600 && s.h>345){
    const x=s.w-39,b=s.h-79;
    line(ctx,path([[x,b-24],[x,b],[x+18,b]]),'#d0e0df',1.2);
    label(ctx,'+Y',x,b-34,11,'#ccdddd','center');
    label(ctx,'+X',x+14,b+10,11,'#ccdddd','center');
  }
}
const backdrop=document.createElement('canvas');
let oldView;
function drawMap(m){
  const [ctx,w,h,px]=canvas($('map'));
  s.w=w;s.h=h;s.px=px;
  const upper=w<550?54:62,lower=w<550?52:54;
  s.mid=(h+upper-lower)*.5;
  s.fit=min((h-upper-lower)/77,(w-54)/66);
  s.sc=s.zoom*s.fit;
  if(s.run && s.zoom>1.2 && !s.follow && s.page!=='ball'){
    const u=X(m.pose[1]),v=Y(m.pose[2]);
    if(u<24||u>w-65||v<42||v>h-46)setView(m.pose[1],m.pose[2],s.zoom,true);
  }
  if(s.follow){s.cx=m.pose[1];s.cy=m.pose[2];}
  const cache=[w,h,px,s.sc,s.cx,s.cy,on('showHeight')].join();
  if(cache!==oldView){
    backdrop.width=$('map').width;backdrop.height=$('map').height;
    const c=backdrop.getContext('2d');c.scale(px,px);drawBase(c);oldView=cache;
  }
  ctx.drawImage(backdrop,0,0,w,h);
  drawMoving(ctx,m);
  drawScale(ctx);
}
const graphBase=document.createElement('canvas');
let oldGraph;
function drawProfiles(m){
  const [ctx,w,h,px]=canvas($('plots'));
  if(w<2||h<2)return;
  const x=t=>1+t/d.duration_s*(w-2);
  const mid=(h-14)/2;
  const scale=(j,n)=>j===5?(1-n)/1.64*(mid-6)+3:mid+(13-n)/26*(mid-6)+3;
  const dims=[w,h,px].join();
  if(dims!==oldGraph){
    oldGraph=dims;graphBase.width=$('plots').width;graphBase.height=$('plots').height;
    const c=graphBase.getContext('2d');c.scale(px,px);
    const lines=new Path2D();
    for(const step of d.steps){
      const u=x(step.t);
      lines.moveTo(u,0);lines.lineTo(u,2*mid);
    }
    line(c,lines,'#86c2c32d',1);
    for(const [j,color] of [[5,orange],[7,mint]]){
      const zero=scale(j,0);
      line(c,path([[0,zero],[w,zero]]),'#73919788',1);
      const points=frames.map(q=>[x(q[0]),scale(j,q[j])]);
      const p=path(points);
      line(c,p,color,1);
      p.lineTo(w,zero);p.lineTo(0,zero);p.closePath();
      c.fillStyle=color+'33';c.fill(p);
    }
    c.font='11px '+mono;c.fillStyle='#b9cccd';c.textBaseline='bottom';
    for(let t=0;t<d.duration_s-120;t+=w>450?180:420){
      c.textAlign=t===0?'left':'center';c.fillText(time(t,0),x(t),h);
    }
    c.textAlign='right';c.fillText('22:50',w,h);
  }
  ctx.drawImage(graphBase,0,0,w,h);
  const u=x(s.t);
  line(ctx,path([[u,0],[u,2*mid]]),paper,1.4);
  for(const j of [5,7])circle(ctx,u,scale(j,m.pose[j]),3.2,paper,dark);
}
function drawFlight(m){
  if(s.page!=='ball')return;
  const [c,w,h]=canvas($('height'));
  if(w<2||h<2)return;
  const x=t=>11+(w-22)*(t-478.102)/2.22, y=z=>h-22-z*38;
  c.font='11px '+mono;c.textBaseline='middle';
  for(let n=0;n<3;n++)line(c,path([[0,y(n)],[w,y(n)]]),'#c3c4b8',1);
  const curve=path(flight.map(q=>[x(q[0]),y(q[3])]));
  line(c,curve,dark,2);
  c.fillStyle='#485957';c.textAlign='left';c.fillText('478,102 s',1,h-8);
  c.textAlign='right';c.fillText('480,322 s',w-1,h-8);
  for(const [i,e] of d.rebounds.entries()){
    const u=x(e.interval_s[0]),v=y(e.centre_m[2]);
    circle(c,u,v,8,i===0||i===3?'#ac3b18':dark);
    c.textAlign='center';c.fillStyle=paper;c.fillText(String(i+1),u,v);
  }
  const inFlight=s.t>=478.102 && s.t<=480.322;
  $('alt').textContent=inFlight?fmt(m.ball[2],3)+' m':'—';
  $('scrub').value=clamp(s.t,478.102,480.322);
  if(inFlight){
    const u=x(s.t);
    line(c,path([[u,0],[u,h-20]]),'#bc481f',1.2);
    circle(c,u,y(m.ball[2]),4,gold,dark,1.3);
  }
  for(const [j,el] of [...$('hits').children].entries()){
    el.classList.toggle('active',j===0?s.t>=478.1 && s.t<=478.102:m.hit===j-1);
  }
}
function refresh(){
  if(!frames)return;
  const m=read(s.t),i=m.step.step;
  const event = d.events.find((e,j)=>s.t>=e.t && s.t<e.t+[8,7,2.2221,5,5,36.4,6][j]);
  const fly = (s.t>=478.1 && s.t<=480.322);
  const passage = d.rebounds.filter(e=>s.t>=+e.interval_s[0].toFixed(8)).length;
  const detail = fly ? (passage===0?'Lancer du ballon':hitText[passage-1]) : event?.label;
  $('scope').textContent=detail ? (fly?'Vol du ballon':'Événement simulé') : 'Campus simulé';
  $('clock').textContent=time(s.t,s.page==='ball'?3:1);
  $('clock').title=fmt(s.t,5)+' s';
  $('seek').value=s.t;
  $('seek').setAttribute('aria-valuetext',time(s.t));
  $('velocity').textContent=fmt(m.pose[5],2)+' m/s';
  $('pitch').textContent=fmt(m.pose[7],2)+'°';
  $('currentNo').textContent=detail ? (fly && passage>0 ? passage+'/4':'') : two(i+1);
  $('currentName').textContent=detail || m.step.label;
  $('futureKey').hidden=!on('showAll');
  $('planKey').hidden=!(on('showPlan')&&m.plan);
  $('dogKey').hidden=!m.actors[10];
  $('barKey').hidden=!m.actors[9];
  $('carKey').hidden=!m.actors[8];
  if(s.selected!==i){
    for(const [j,el] of [...$('stepsList').querySelectorAll('button')].entries()){
      el.classList.toggle('active',j===i);el.classList.toggle('done',j<i);
      el.setAttribute('aria-current',j===i?'step':'false');
      if(j===i && s.page==='steps' && window.innerWidth>860 && (s.run || s.page==='steps') && !$('pages').matches(':hover')){
        $('pages').scrollTop=el.offsetTop-$('stepsList').offsetTop-$('pages').clientHeight/3;
      }
    }
    s.selected=i;
  }
  for(const [j,el] of [...$('eventsList').querySelectorAll('button')].entries()){
    el.classList.toggle('active',abs(s.t-sceneTime(j))<.00001);
  }
  drawMap(m);drawProfiles(m);drawFlight(m);
}
const eventText=[
  'Le véhicule remonte la rue. Vue à +0,1 s, dès sa première position enregistrée.',
  'Les passants s’engagent sur la place.',
  'Le ballon de 430 g touche deux fois la coque. Vue à +2 ms.',
  'Le battant pivote à l’entrée de la bibliothèque.',
  'La balle rose du parc est distincte du ballon de la place. Vue à +0,1 s.',
  'La barrière ferme l’allée du marché pendant 36,4 s. Vue à +2 ms.',
  'L’allée se libère. Vue à +2 ms. Du marché à la sortie ouest, le trajet totalise 102,2 m en 279,8 s.'
];
const hitText=['Coque gauche · 1','Main courante','Rampe à 8°','Coque gauche · 2'];
function row(parent,index,title,subtitle,t,click,precision=1){
  const el=document.createElement('button');el.className='row';
  el.innerHTML='<span class="id">'+index+'</span><span><b>'+title+'</b><small>'+subtitle+'</small></span><time>'+time(t,precision)+'</time>';
  el.title=fmt(t,precision)+' s';
  el.onclick=click;$(parent).appendChild(el);
}
function lists(){
  for(const e of d.steps){
    row('stepsList',two(e.number),e.label,fmt(e.path)+' m · '+fmt(e.took)+' s',e.t,()=>stepView(e));
  }
  for(const [i,e] of d.events.entries()){
    row('eventsList',String.fromCharCode(65+i),e.label,eventText[i],e.t,()=>scene(i));
  }
  row('hits','↑','Lancer','Première pose à 478,102 s',478.1,()=>cue(478.1),3);
  for(const [i,e] of d.rebounds.entries()){
    const t=+e.interval_s[0].toFixed(8);
    row('hits',i+1,hitText[i],fmt(e.peak_N,2)+' N · '+fmt(e.normal_Ns,3)+' N·s',t,()=>cue(t),i===0?3:i===1?4:5);
  }
}
function toMap(){
  $('layers').hidden=true;$('legend').setAttribute('aria-expanded','false');
  if(matchMedia('(max-width:860px)').matches)window.scrollTo(0,0);
}
function page(p){
  const was=s.page;s.page=p;document.body.classList.toggle('ballView',p==='ball');
  if(was==='ball' && p!=='ball'){
    rate(s.savedRate);s.until=null;
  }
  if(p==='ball' && was!=='ball'){s.savedRate=s.rate;rate(.1);}
  for(const [name,id] of [['steps','stepsList'],['events','eventsList'],['ball','flight']]){
    $(id).hidden=p!==name;pressed(name+'Tab',p===name);
  }
  if(p!==was){
    $('pages').scrollTop=0;
    if(p==='steps' && s.selected>=0){
      const current=$('stepsList').children[s.selected];
      $('pages').scrollTop=current.offsetTop-$('stepsList').offsetTop-60;
    }
  }
}
function setView(x,y,zoom,follow=false){
  s.cx=x;s.cy=y;s.zoom=clamp(zoom,.64,42);
  s.follow=follow;pressed('follow',follow);
}
function full(){setView(22,-7.8,1);}
function around(x,y,width,height){
  const k=min((s.w-84)/width,(s.h-114)/height);
  setView(x,y,k/s.fit);
}
function stepView(e){
  stop();s.until=null;page('steps');s.t=e.t;
  around(...e.target.slice(0,2),15,14);
  toMap();refresh();
}
function sceneTime(i){
  // Event timestamps are scenario triggers. For a discrete change of visibility,
  // show the first sampled state of the change, never draw an invented start pose.
  const t=d.events[i].t;
  if(i===2)return flight[0][0];
  if(i===0 || i>=4)return frames[prevIndex(frames,t)+1][0];
  return t;
}
function scene(i){
  stop();s.until=null;page('events');s.t=sceneTime(i);
  const m=read(s.t);toMap();
  if(i===2){cue(flight[0][0]);return;}
  if(i===0)around(2,-32,23,34);
  else if(i===1)around(9,-9,17,14);
  else if(i===3)around(20.3,-1,6,6);
  else if(i===4)around(46.4,.4,10,9);
  else if(i>4)around(19,25.6,15,12);
  else around(m.pose[1],m.pose[2],16,16);
  rate(i===0?1:2);refresh();
}
function cue(t){
  stop();s.until=null;page('ball');s.t=t;rate(.1);
  s.w=$('map').clientWidth;s.h=$('map').clientHeight;
  s.fit=min((s.h-(s.w<550?106:116))/77,(s.w-54)/66);
  around(10.98,5.05,6.6,5.8);
  toMap();refresh();
}
let raf=0,last=0;
function stop(){
  s.run=false;
  cancelAnimationFrame(raf);
  $('play').innerHTML=icon('play');$('play').title='Lecture';
  $('play').setAttribute('aria-label','Lecture');
}
function tick(now){
  if(!s.run)return;
  const end=s.until??d.duration_s;
  s.t=min(end,s.t+min(.25,(now-last)/1000)*s.rate);
  last=now;refresh();
  if(s.t>=end){s.until=null;stop();}else raf=requestAnimationFrame(tick);
}
function play(){
  if(!frames)return;
  if(s.run){stop();return;}
  if(s.t>=d.duration_s){s.t=0;full();page('steps');}
  if(s.page==='ball'){
    if(s.t>=480.322)s.t=478.102;
    s.until=480.322;
  }
  s.run=true;last=performance.now();
  $('play').innerHTML=icon('pause');$('play').title='Pause';
  $('play').setAttribute('aria-label','Pause');
  raf=requestAnimationFrame(tick);
}
function rate(r){s.rate=r;$('speed').value=String(r);}
function seek(t){
  stop();s.until=null;s.t=clamp(t,0,d.duration_s);
  if(s.page==='ball' && (s.t<478.1 || s.t>480.322)){page('steps');full();}
  if(s.page!=='ball' && !s.follow && s.zoom>1.1)full();
  refresh();
}
function zoomAt(factor,px=s.w/2,py=s.mid){
  const [x,y]=world(px,py);
  const z=clamp(s.zoom*factor,.64,42),r=s.zoom/z;
  setView(x+(s.cx-x)*r, y+(s.cy-y)*r,z);
  refresh();
}
function gestures(){
  const map=$('map'), pointers=new Map();
  let dragged=false;
  const xy=e=>{
    const b=map.getBoundingClientRect();
    return [e.clientX-b.left,e.clientY-b.top];
  };
  const buttonAt=([x,y])=>s.buttons.find(({box:[u,v,w,h]})=>x>=u&&x<=u+w&&y>=v&&y<=v+h);
  map.onwheel=e=>{e.preventDefault();zoomAt(Math.exp(-clamp(e.deltaY,-150,150)*.0025),...xy(e));};
  map.onpointerdown=e=>{
    if(e.button!==0)return;
    map.setPointerCapture(e.pointerId);
    pointers.set(e.pointerId,xy(e));
    dragged=pointers.size>1;
  };
  map.onpointermove=e=>{
    const here=xy(e),from=pointers.get(e.pointerId);
    if(!from){map.style.cursor=buttonAt(here)?'pointer':'grab';return;}
    const dx=here[0]-from[0],dy=here[1]-from[1];
    if(!dragged && Math.hypot(dx,dy)<4)return;
    dragged=true;pointers.set(e.pointerId,here);map.style.cursor='grabbing';
    if(pointers.size===2){
      const other=[...pointers.values()].find(p=>p!==here);
      const dist=p=>max(1,Math.hypot(other[0]-p[0],other[1]-p[1]));
      zoomAt(dist(here)/dist(from),...other);
    }else{
      setView(s.cx-dx/s.sc,s.cy+dy/s.sc,s.zoom);refresh();
    }
  };
  map.onpointerup=e=>{
    const tap=pointers.has(e.pointerId)&&!dragged;
    pointers.delete(e.pointerId);map.style.cursor='grab';
    if(tap){
      const btn=buttonAt(xy(e));
      if(btn)stepView(d.steps[btn.index-1]);
    }
  };
  map.onpointercancel=e=>pointers.delete(e.pointerId);
  document.addEventListener('keydown',e=>{
    if($('notes').open||e.altKey||e.ctrlKey||e.metaKey||e.target.matches('button,input,select'))return;
    if(e.code==='Space'){e.preventDefault();play();return;}
    if(e.target===map){
      const vectors={ArrowLeft:[-1,0],ArrowRight:[1,0],ArrowUp:[0,1],ArrowDown:[0,-1]};
      if(vectors[e.key]){
        const [u,v]=vectors[e.key];e.preventDefault();
        setView(s.cx+u*50/s.sc,s.cy+v*50/s.sc,s.zoom);refresh();return;
      }
    }
    if(e.key==='+' || e.key==='=')zoomAt(1.35);
    if(e.key==='-')zoomAt(1/1.35);
    if(e.key==='ArrowRight'||e.key==='ArrowLeft'){
      seek(s.t+(e.key==='ArrowRight'?5:-5));e.preventDefault();
    }
    if(e.key==='Escape')toMap();
  });
}
function controls(){
  $('play').onclick=play;
  $('prev').onclick=()=>seek(d.steps.filter(e=>e.t<s.t-.001).at(-1)?.t??0);
  $('next').onclick=()=>seek(d.steps.find(e=>e.t>s.t+.001)?.t??d.duration_s);
  $('reset').onclick=()=>{full();page('steps');seek(0);$('pages').scrollTop=0;};
  $('speed').onchange=e=>rate(+e.target.value);
  $('seek').oninput=e=>seek(+e.target.value);
  $('scrub').oninput=e=>{
    stop();s.until=null;s.t=+e.target.value;
    around(10.98,5.05,6.6,5.8);refresh();
  };
  $('plus').onclick=()=>zoomAt(1.5);
  $('minus').onclick=()=>zoomAt(1/1.5);
  $('overview').onclick=()=>{full();refresh();};
  $('follow').onclick=()=>{
    if(s.follow)full();
    else setView(s.cx,s.cy,max(4,s.zoom),true);
    refresh();
  };
  $('legend').onclick=()=>{
    const panel=$('layers');panel.hidden=!panel.hidden;
    $('legend').setAttribute('aria-expanded',String(!panel.hidden));
  };
  for(const name of ['showAll','showPlan','showHeight','showTags']){
    $(name).onchange=()=>{if(name==='showHeight')terrain=makeTerrain();refresh();};
  }
  $('eventsTab').onclick=()=>{page('events');refresh();};
  $('stepsTab').onclick=()=>{page('steps');refresh();};
  $('ballTab').onclick=()=>cue(478.102);
  $('replay').onclick=()=>{cue(478.102);s.until=480.322;play();};
  document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
  const observer=new ResizeObserver(()=>refresh());
  for(const id of ['map','plots','height']) observer.observe($(id));
  gestures();
}
async function start(){
  if(!globalThis.crypto?.subtle||!window.DecompressionStream){
    throw Error('Veuillez ouvrir le fichier local avec un navigateur récent compatible avec Web Crypto et DecompressionStream.');
  }
  [d,prior,plans,extra]=await Promise.all(DATA.map(unpack));
  frames=d.frames;flight=extra.flight;
  if(frames.length!==META.counts.poses || flight.length!==META.counts.flight || plans.length!==META.counts.plans){
    throw Error('Enregistrement incomplet');
  }
  terrain=makeTerrain();geoms=fixed();route=path(frames,1);
  lists();controls();full();refresh();
  $('status').hidden=true;
  document.documentElement.dataset.ready='true';
}
start().catch(e=>{
  $('status').textContent='Lecture impossible. '+e.message;
  console.error(e);
});
