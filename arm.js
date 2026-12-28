// Two-link robot arm. The pen follows a queue of points; inverse kinematics finds the joint angles.
{
const cv=document.getElementById('arm'),g=cv.getContext('2d');
const still=matchMedia('(prefers-reduced-motion: reduce)').matches;
// The portrait: each line is one stroke of x,y points, smoothed into a curve. Stubble is a list of dots.
const box={x:108,y:65,w:377,h:500};
const strokes=[
 '200,318 203,345 207,365 216,386 232,406 252,423 272,435 292,441 310,442 330,438 350,428 365,413 379,393 392,375 398,350 401,314',
 '160,263 155,235 151,200 147,165 153,140 168,118 188,100 215,91 245,86 262,72 285,65 308,66 330,72 350,84 370,93 395,102 415,120 430,145 439,167 438,190 434,215 430,240 426,264',
 '198,316 193,290 196,260 202,230 207,205 212,180 222,161 240,152 262,143 285,138 310,141 335,140 353,144 367,158 375,176 384,195 396,213 401,240 400,270 401,312',
 '256,90 232,99 206,116 187,142 178,178 180,215',
 '288,80 262,96 236,112 214,138',
 '292,96 272,104 252,120 236,142',
 '224,98 198,122 180,152',
 '304,78 335,88 365,108 388,140 399,182',
 '300,96 330,104 354,120 370,147',
 '414,134 424,165 420,205 415,238',
 '165,155 163,195 171,240',
 '168,273 158,277 159,292 166,315 170,332 182,343 202,346',
 '173,286 181,300 187,322',
 '424,266 428,275 423,300 417,322 408,338 398,345',
 '416,284 410,302 407,322',
 '214,261 222,250 236,244 256,245 276,250 291,254 291,259 276,257 256,254 236,254 222,259 232,249 254,249 284,255',
 '317,254 332,249 350,244 370,241 381,246 388,256 370,250 350,252 332,257 317,259 317,255 345,248 368,245 381,250',
 '229,279 238,271 248,267 259,267 268,273 276,280 262,282 248,282 238,279',
 '331,277 339,270 350,266 361,267 369,272 376,277 366,281 354,282 341,281 331,277',
 '261,274 259,278 255,281 250,280 247,276 247,272 250,268 255,267 259,270 261,274 258,274 254,278 250,274 254,270 257,274 254,276 252,274 254,272',
 '359,273 357,277 353,280 348,279 345,275 345,271 348,267 353,266 357,269 359,273 356,273 352,277 348,273 352,269 355,273 352,275 350,273 352,271',
 '233,267 246,261 260,261 271,266',
 '334,265 347,260 361,260 372,265',
 '297,286 294,304 288,316',
 '283,317 277,327 280,335 288,337 297,339 306,343 315,339 325,337 333,335 335,327 329,317',
 '264,359 276,363 291,366 306,367 321,366 335,363 346,359',
 '283,358 294,355 302,354 307,355 312,354 320,355 330,358',
 '292,381 300,384 308,385 316,384 323,381',
 '217,390 218,414 216,433 213,455 226,480 245,506 264,532 290,560',
 '379,395 378,420 380,437 382,452 375,472 366,496 354,518 330,538 304,548 290,560',
 '216,433 203,455 192,478 195,518 202,560 217,547 236,531 252,528',
 '380,437 389,458 399,476 402,512 400,564 385,549 364,531',
 '192,478 165,487 135,498 108,510',
 '399,476 430,487 460,500 485,512'];
const stubble='214,364 216,373 222,379 226,388 234,388 232,380 246,379 253,374 258,381 258,389 249,388 251,396 239,397 245,407 254,408 254,416 262,412 264,420 273,415 270,406 278,406 275,396 265,397 267,386 285,397 293,397 295,405 301,411 306,416 313,409 318,401 324,407 321,417 329,418 324,428 314,425 311,432 305,426 296,432 285,430 286,421 295,420 288,411 303,401 329,396 337,398 338,389 348,387 356,388 359,396 365,402 371,394 365,387 362,380 371,381 378,383 382,372 388,361 353,378 350,396 348,404 342,411 335,408 344,420 338,426 351,415 356,409 372,425 360,437 368,447 363,460 350,461 337,454 348,446 338,471 325,474 308,467 307,454 320,454 294,460 284,453 271,452 274,465 255,463 247,450 259,446 242,437 232,448 228,426 273,427 293,473 270,354 277,349 272,344 266,345 260,351 287,348 295,346 308,348 320,346 328,348 334,346 340,351 348,353';
const parse=s=>s.split(' ').map(q=>q.split(',').map(Number));
let w=0,h=0,base,L1,L2,pen,queue=[],ink=[],down=false,visible=true,running=false,own=false;

function reach(p){ // keep a point inside what the arm can touch
  const dx=p.x-base.x,dy=p.y-base.y,d=Math.hypot(dx,dy)||1,m=Math.min(Math.max(d,Math.abs(L1-L2)+30),L1+L2-2);
  return {x:base.x+dx/d*m,y:base.y+dy/d*m,up:p.up};
}
function portrait(){
  const s=Math.min(w*.54/box.w,h*.84/box.h),ox=w*.03-box.x*s,oy=h*.09-box.y*s,out=[];
  const put=(x,y,o)=>out.push({x:ox+x*s,y:oy+y*s,...o});
  for(const line of strokes){
    const p=parse(line),n=p.length-1;put(...p[0],{up:true});
    for(let i=0;i<n;i++){ // Catmull-Rom curve through the points
      const a=p[Math.max(i-1,0)],b=p[i],c=p[i+1],d=p[Math.min(i+2,n)];
      for(let k=1;k<=8;k++){const t=k/8,f=j=>.5*(2*b[j]+(c[j]-a[j])*t+(2*a[j]-5*b[j]+4*c[j]-d[j])*t*t+(3*b[j]-a[j]-3*c[j]+d[j])*t*t*t);put(f(0),f(1))}
    }
  }
  for(const [x,y] of parse(stubble))put(x,y,{up:true,dot:true});
  out.push({x:w*.57,y:h*.08,up:true}); // move the arm out of the way when finished
  return out;
}
function size(){
  const r=devicePixelRatio||1,nw=cv.clientWidth,nh=cv.clientHeight;
  if(nw===w&&nh===h)return;
  w=nw;h=nh;cv.width=w*r;cv.height=h*r;g.setTransform(r,0,0,r,0,0);
  base={x:w*.68,y:h-26};
  const far=Math.max(...portrait().map(p=>Math.hypot(p.x-base.x,p.y-base.y)));L1=far*.5;L2=far*.53; // links just long enough for the portrait
  pen={x:w*.6,y:h*.3};restart();
}
function restart(){ink=[];queue=portrait();if(still){ink=queue;pen=queue[queue.length-1];queue=[]}wake()}
function step(dt){ // dt is 1 at 60 frames a second, so the speed is the same on every screen
  let left=own?Math.max(5,w/110)+queue.length*(down?.05:0):Math.max(5.5,h/58); // the portrait takes about 10 seconds
  left*=dt;
  while(queue.length&&left>0){
    const t=queue[0],fast=t.up?2:1,d=Math.hypot(t.x-pen.x,t.y-pen.y)/fast; // quicker with the pen lifted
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
  g.strokeStyle='#b9d63a';const lw=own?Math.max(4,w/110):Math.max(1.9,h/180);g.lineWidth=lw;g.lineCap=g.lineJoin='round';g.beginPath();
  for(const p of ink)p.up?g.moveTo(p.x,p.y):g.lineTo(p.x,p.y);
  if(ink.length&&queue.length&&!queue[0].up)g.lineTo(pen.x,pen.y);
  g.stroke();
  for(const p of ink)if(p.dot)dot(p,lw*.55,'#b9d63a');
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
let last=0;
function frame(now){step(last?Math.min((now-last)/16.7,8):1);last=now;draw();if((queue.length||down)&&visible)requestAnimationFrame(frame);else{running=false;last=0}}
function wake(){if(!running){running=true;requestAnimationFrame(frame)}}
function at(e,up){const r=cv.getBoundingClientRect();return reach({x:e.clientX-r.left,y:e.clientY-r.top,up})}
cv.addEventListener('pointerdown',e=>{if(e.button)return;if(!own){ink=[];queue=[];own=true}down=true;cv.setPointerCapture(e.pointerId);queue.push(at(e,true));wake()});
cv.addEventListener('pointermove',e=>{if(down){queue.push(at(e,false));wake()}});
for(const t of ['pointerup','pointercancel'])cv.addEventListener(t,()=>{down=false});
document.getElementById('again').addEventListener('click',()=>{own=false;restart()});
const ro=new ResizeObserver(()=>{own=false;size()});ro.observe(cv);
const io=new IntersectionObserver(x=>{visible=x[0].isIntersecting;if(visible)wake()});io.observe(cv);
}
