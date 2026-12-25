// Clips start, muted, the first time they scroll into view. Short loops hide their controls; click one to pause it.
{
const still=matchMedia('(prefers-reduced-motion: reduce)').matches;
if(!still){
  const io=new IntersectionObserver(es=>{for(const e of es){
    const v=e.target;
    if(e.isIntersecting&&!v.dataset.seen){v.dataset.seen=1;v.play().catch(()=>{v.controls=true})}
    else if(!e.isIntersecting&&!v.paused){v.pause();delete v.dataset.seen}
  }},{threshold:.4});
  for(const v of document.querySelectorAll('video')){
    if(v.closest('.gallery')){v.controls=false;v.addEventListener('click',()=>v.paused?v.play():v.pause())}
    io.observe(v);
  }
}
}
