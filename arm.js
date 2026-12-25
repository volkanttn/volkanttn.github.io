// Two-link robot arm. The pen follows a queue of points; inverse kinematics finds the joint angles.
{
const cv=document.getElementById('arm'),g=cv.getContext('2d');
const still=matchMedia('(prefers-reduced-motion: reduce)').matches;
// The duck, in a 300 x 220 box. Each path is one stroke.
const duck=['M76 122C52 108 54 56 94 54C130 54 134 90 120 112C150 122 200 120 244 88C252 146 214 192 150 192C92 192 62 160 76 122',
 'M60 84C44 82 26 92 20 102C34 110 52 108 63 104','M86 82a5 5 0 1 0 10 0a5 5 0 1 0-10 0',
 'M128 142C148 170 190 164 206 134','M8 206C50 196 90 214 140 205S205 198 250 206'];
let w=0,h=0,base,L1,L2,pen,queue=[],ink=[],down=false,visible=true,running=false;

function reach(p){ // keep a point inside what the arm can touch
  const dx=p.x-base.x,dy=p.y-base.y,d=Math.hypot(dx,dy)||1,m=Math.min(Math.max(d,Math.abs(L1-L2)+30),L1+L2-2);
  return {x:base.x+dx/d*m,y:base.y+dy/d*m,up:p.up};
}
function duckPoints(){
  const s=Math.min(w*.6/300,h*.66/220),ox=w*.03,oy=h*.24,out=[];
  for(const d of duck){
    const p=document.createElementNS('http://www.w3.org/2000/svg','path');p.setAttribute('d',d);
    const n=p.getTotalLength();
    for(let i=0;i<=n;i+=2){const q=p.getPointAtLength(i);out.push({x:ox+q.x*s,y:oy+q.y*s,up:i===0})}
  }
  return out;
}
function size(){
  const r=devicePixelRatio||1,nw=cv.clientWidth,nh=cv.clientHeight;
  if(nw===w&&nh===h)return;
  w=nw;h=nh;cv.width=w*r;cv.height=h*r;g.setTransform(r,0,0,r,0,0);
  base={x:w*.68,y:h-26};
  const far=Math.max(...duckPoints().map(p=>Math.hypot(p.x-base.x,p.y-base.y)));L1=far*.5;L2=far*.53; // links just long enough for the duck
  pen={x:w*.6,y:h*.3};restart();
}
function restart(){ink=[];queue=duckPoints();if(still){ink=queue;pen=queue[queue.length-1];queue=[]}wake()}
function step(){
  let left=Math.max(5,w/110)+queue.length*(down?.05:0);
  while(queue.length&&left>0){
    const t=queue[0],d=Math.hypot(t.x-pen.x,t.y-pen.y);
    if(d<=left){pen={x:t.x,y:t.y};ink.push(t);queue.shift();left-=d}
    else{pen={x:pen.x+(t.x-pen.x)/d*left,y:pen.y+(t.y-pen.y)/d*left};left=0}
  }
}
function link(a,b,ra,rb,fill,shade){
  const t=Math.atan2(b.y-a.y,b.x-a.x),n=t+Math.PI/2,c=Math.cos(n),s=Math.sin(n);
  g.fillStyle=fill;g.beginPath();g.arc(a.x,a.y,ra,n,n+Math.PI);g.arc(b.x,b.y,rb,n+Math.PI,n);g.closePath();g.fill();
  const k=c*.4+s>0?1:-1; // shadow on the lower side; light comes from above
  g.fillStyle=shade;g.beginPath();g.moveTo(a.x+c*ra*k,a.y+s*ra*k);g.lineTo(b.x+c*rb*k,b.y+s*rb*k);
  g.lineTo(b.x+c*rb*k*.3,b.y+s*rb*k*.3);g.lineTo(a.x+c*ra*k*.3,a.y+s*ra*k*.3);g.closePath();g.fill();
}
function dot(p,r,c){g.fillStyle=c;g.beginPath();g.arc(p.x,p.y,r,0,7);g.fill()}
function draw(){
  g.clearRect(0,0,w,h);
  g.strokeStyle='#b9d63a';g.lineWidth=Math.max(4,w/110);g.lineCap=g.lineJoin='round';g.beginPath();
  for(const p of ink)p.up?g.moveTo(p.x,p.y):g.lineTo(p.x,p.y);
  if(ink.length&&queue.length&&!queue[0].up)g.lineTo(pen.x,pen.y);
  g.stroke();
  const dx=pen.x-base.x,dy=pen.y-base.y,d=Math.min(Math.hypot(dx,dy),L1+L2-1);
  const a=Math.atan2(dy,dx)+Math.acos(Math.max(-1,Math.min(1,(L1*L1+d*d-L2*L2)/(2*L1*d))));
  const elbow={x:base.x+Math.cos(a)*L1,y:base.y+Math.sin(a)*L1},u=Math.max(.6,Math.min(1.15,w/560));
  g.fillStyle='#251a5e';g.beginPath();g.roundRect(base.x-62*u,h-22,124*u,40,8);g.fill();
  g.fillStyle='#d96a0c';g.beginPath();g.moveTo(base.x-44*u,h-22);g.lineTo(base.x-26*u,base.y-14);g.lineTo(base.x+26*u,base.y-14);g.lineTo(base.x+44*u,h-22);g.fill();
  link(base,elbow,30*u,22*u,'#ff8a1f','#e07010');
  link(elbow,pen,20*u,7*u,'#ff9d42','#e87a1a');
  dot(base,17*u,'#251a5e');dot(base,7*u,'#fff');dot(elbow,13*u,'#251a5e');dot(elbow,5*u,'#fff');
  dot(pen,9*u,'#fff');dot(pen,4*u,'#33267a');
}
function frame(){step();draw();if((queue.length||down)&&visible)requestAnimationFrame(frame);else running=false}
function wake(){if(!running){running=true;requestAnimationFrame(frame)}}
function at(e,up){const r=cv.getBoundingClientRect();return reach({x:e.clientX-r.left,y:e.clientY-r.top,up})}
let own=false;
cv.addEventListener('pointerdown',e=>{if(e.button)return;if(!own){ink=[];queue=[];own=true}down=true;cv.setPointerCapture(e.pointerId);queue.push(at(e,true));wake()});
cv.addEventListener('pointermove',e=>{if(down){queue.push(at(e,false));wake()}});
for(const t of ['pointerup','pointercancel'])cv.addEventListener(t,()=>{down=false});
document.getElementById('again').addEventListener('click',()=>{own=false;restart()});
const ro=new ResizeObserver(()=>{own=false;size()});ro.observe(cv);
const io=new IntersectionObserver(x=>{visible=x[0].isIntersecting;if(visible)wake()});io.observe(cv);
}
