// Equations, chapter links and the complete text are in the static document.
const byId=id=>document.getElementById(id);
const contents=byId('contents');
const toc=contents.querySelector('.toc');
const narrow=matchMedia('(max-width: 890px)');
const rows=Array.from(toc.querySelectorAll('.chapter-item'));
const index=Array.from(toc.querySelectorAll('a[href^="#"]'),link=>({
  link, target:byId(decodeURIComponent(link.hash.slice(1))),
  row:link.closest('.chapter-item')
}));
let previous,expanded;

function openSections(row){
  for(const r of rows){
    const active=r===row;
    r.querySelector('ol').hidden=!active;
    r.querySelector('button').setAttribute('aria-expanded',String(active));
  }
  expanded=row;
}
function revealLink(link){
  if(!contents.open||!link.getClientRects().length)return;
  const panel=toc.getBoundingClientRect(),target=link.getBoundingClientRect();
  if(target.bottom>panel.bottom)toc.scrollTop+=target.bottom-panel.bottom+12;
  else if(target.top<panel.top)toc.scrollTop-=panel.top-target.top+12;
}
for(const row of rows){
  const toggle=row.querySelector('button');
  toggle.hidden=false;
  toggle.addEventListener('click',()=>{
    openSections(expanded===row?null:row);
    revealLink(toggle);
  });
}

function markSection(){
  // Locate the last heading above the reading line. A binary search avoids
  // measuring every equation on every scroll.
  const y=narrow.matches?104:68;
  let left=0,right=index.length;
  while(left+1<right){
    const middle=(left+right)>>1;
    if(index[middle].target.getBoundingClientRect().top<=y)left=middle;
    else right=middle;
  }
  const current=index[left];
  if(previous===current)return;
  previous?.link.removeAttribute('aria-current');
  previous?.row?.classList.remove('current-chapter');
  current.link.setAttribute('aria-current','location');
  current.row?.classList.add('current-chapter');
  if(!toc.contains(document.activeElement)){
    if(!previous||current.row!==previous.row)openSections(current.row);
    revealLink(current.link);
  }
  previous=current;
}
let queued=false;
function scheduleMarker(){
  if(queued)return;
  queued=true;
  requestAnimationFrame(()=>{queued=false;markSection()});
}
function arrange(){
  contents.open=!narrow.matches;
  previous?.link.removeAttribute('aria-current');
  previous?.row?.classList.remove('current-chapter');
  previous=null;
  scheduleMarker();
}
toc.addEventListener('click',event=>{
  const link=event.target.closest('a[href^="#"]');
  if(!link||event.button||event.metaKey||event.ctrlKey||event.shiftKey||event.altKey)return;
  openSections(link.closest('.chapter-item'));
  if(narrow.matches)contents.open=false;
  // Move the keyboard cursor into the article, past the remaining links.
  const target=byId(decodeURIComponent(link.hash.slice(1)));
  target.tabIndex=-1;
  target.focus({preventScroll:true});
});
contents.addEventListener('toggle',()=>{
  if(contents.open&&previous)revealLink(previous.link);
});
contents.addEventListener('keydown',event=>{
  if(event.key==='Escape'&&contents.open){contents.open=false;contents.querySelector('summary').focus();}
});
narrow.addEventListener('change',arrange);
window.addEventListener('scroll',scheduleMarker,{passive:true});
window.addEventListener('resize',scheduleMarker);
window.addEventListener('load',scheduleMarker);
arrange();

// This widget calculates the mesh and ideal work only. The planner performs
// the nonlinear rollouts and checks whether the chosen grid is feasible.
const form=byId('gridExample');
const link=byId('gridLink');
const fields=form.elements;
form.hidden=false;
const fmt=value=>String(+value.toPrecision(6));
const display=(id,value)=>{byId(id).textContent=value;};
function update(){
  const links=fields.links.valueAsNumber,samples=fields.samples.valueAsNumber;
  const seconds=fields.seconds.valueAsNumber,horizon=fields.horizon.valueAsNumber;
  const n=samples-1;
  fields.horizon.max=String(fields.samples.validity.valid?n:511);
  const h=seconds/n;
  let error='';
  if(!fields.links.validity.valid)error='Choose one to seven links.';
  else if(!fields.samples.validity.valid)error='Choose 6 to 512 state samples.';
  else if(!fields.seconds.validity.valid)error='Enter a duration from 1 to 40 seconds.';
  else if(!fields.horizon.validity.valid)error='Choose a look-ahead from 1 to '+n+' intervals.';
  else if(n+Math.round(2/h)>1024)error='The standard two-second hold brings this grid above 1,024 commands. Increase the duration or use fewer samples.';
  display('gridError',error);
  byId('gridError').hidden=!error;
  if(error){
    link.removeAttribute('href');
    link.setAttribute('aria-disabled','true');
    for(const id of ['gridSpan','gridTotal','gridSize','gridForces','gridDt','gridWork'])display(id,'—');
    byId('gridPreview').style.width='0';
    return;
  }
  link.removeAttribute('aria-disabled');
  link.href='planner.html?'+new URLSearchParams({links,samples,seconds,horizon});
  byId('gridPreview').style.width=(100*horizon/n)+'%';
  display('gridSpan',fmt(h*horizon)+' s');
  display('gridTotal',fmt(seconds)+' s');
  display('gridSize',2*(links+1));
  display('gridForces',n);
  display('gridDt',fmt(1000*h)+' ms');
  display('gridWork',(9.81*links*(links+1)).toFixed(2)+' J');
}
form.addEventListener('input',update);
form.addEventListener('reset',()=>requestAnimationFrame(update));
form.addEventListener('submit',e=>e.preventDefault());
update();
