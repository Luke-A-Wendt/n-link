// Coordinate transform is isotropic: link lengths and the scale of the rail agree.
const f=x=>+x.toFixed(2);
const dot=(x,y,r,fill,stroke='none',w=1)=>'<circle cx="'+f(x)+'" cy="'+f(y)+'" r="'+r+'" fill="'+fill+'" stroke="'+stroke+'" stroke-width="'+w+'"/>';
const line=(pts,color,width,style='')=>'<polyline fill="none" stroke="'+color+'" stroke-linecap="round" stroke-linejoin="round" stroke-width="'+width+'" points="'+pts.map(([x,y])=>f(x)+','+f(y)).join(' ')+'" '+style+'/>';
const label=(x,y,s,a='middle')=>'<text x="'+f(x)+'" y="'+y+'" text-anchor="'+a+'">'+s+'</text>';
const defs='<defs><pattern id="dots" width="24" height="24" x="12" y="12" patternUnits="userSpaceOnUse"><circle r="1.1" cx="12" cy="12" fill="#555" opacity=".49"/></pattern><linearGradient id="casing" x2="0%" y2="100%"><stop stop-color="#fff"/><stop offset="1" stop-color="#a0a0a0"/></linearGradient><radialGradient id="tipMetal" cx=".36" cy=".28" r=".8"><stop stop-color="#fff"/><stop offset=".55" stop-color="#eee"/><stop offset="1" stop-color="#bbb"/></radialGradient></defs>';
export function rig(c){
  const mid=206,n=c.links,L=Math.max(1,c.length);
  // At either rail stop, even a fully horizontal chain must fit. Keep
  // space for the 153-unit drive arrow as well as the joints and wheels.
  const unit=Math.min(177/(n*L),377/(c.rail+n*L),c.live?256/c.rail:Infinity);
  const x=p=>420+p*unit,rail=x(-c.rail),right=x(c.rail);
  function points(z,l=1){
    let X=x(z[0]),Y=mid;const p=[[X,Y]];
    for(let j=1;j<=n;j++){X+=l*unit*Math.cos(z[j]);Y-=l*unit*Math.sin(z[j]);p.push([X,Y]);}
    return p;
  }
  const tip=(z,l=1)=>points(z,l).at(-1);
  const end=x(c.target),spacing=unit*(c.targetLength??1),T=mid-spacing*n;
  const scale=unit<60?2:1;
  let background=c.live?defs:defs+'<rect width="840" height="412" fill="url(#dots)"/>';
  background+=line([[end,mid],[end,T]],'#a0a0a0',1.75,'stroke-dasharray="5 6"');
  if(!c.live)for(let j=1;j<=n;j++)background+=dot(end,mid-j*spacing,j===n?13:5,'#0a0a0a','#a0a0a0',1.5);
  if(c.live)background+=line([[end-8,T],[end+8,T]],'#bbb',1.6)+line([[end,T-8],[end,T+8]],'#bbb',1.6);
  background+=dot(end,T,3,'#bbb')+label(end+(end<604?22:-22),f(T+5),'Upright',end<604?'start':'end');
  background+=line([[rail-35,mid+25],[right+35,mid+25]],'#0a0a0a',11)+line([[rail-35,mid+23],[right+35,mid+23]],'#bbb',3)+line([[rail-35,mid+29],[right+35,mid+29]],'#666',1);
  for(const a of [rail,right])background+=line([[a,mid-13],[a,mid+17]],'#ddd',2,'stroke-dasharray="3 5"')+line([[a,mid+30],[a,mid+37]],'#bbb',2);
  if(!c.live)background+=label(rail-3,mid+56,'−'+c.rail+' m','end')+label(right+3,mid+56,'+'+c.rail+' m','start')+label(420,mid+56,'0');
  for(let j=0;j<=c.rail*4;j++)for(const sign of [-1,1]){
    const a=x(sign*j/4);
    background+=line([[a,mid+30],[a,mid+(j%4?33:37)]],'#555',1.25);
  }
  if(!c.live)background+=line([[30,383],[30+unit*scale,383]],'#a0a0a0',1.5)+label(30,371,scale+' m','start');
  if(!c.live)for(const a of [30,30+unit*scale])background+=line([[a,379],[a,387]],'#a0a0a0',1.5);
  function chain(z,l,ghost=false){
    if(!z)return '';
    const pts=points(z,l),a=pts[0][0];
    if(!Number.isFinite(a))return '';
    if(a<0||a>840)return ghost?label(a<0?24:816,112,'Fixed off rail',a<0?'start':'end'):'';
    if(ghost)return '<g opacity=".83">'+line(pts,'#999',4,'stroke-dasharray="6 5"')+pts.map(p=>dot(...p,6,'#0a0a0a','#999',2)).join('')+'<rect x="'+(a-28)+'" y="195" width="56" height="24" rx="6" fill="none" stroke="#999" stroke-width="2"/></g>';
    let s='<g transform="translate('+f(a)+' '+mid+')">'+[-21,21].map(b=>dot(b,14,9,'#0a0a0a','#bbb',2)+dot(b,14,3,'#666')).join('')+
    '<rect x="-36" y="-13" width="72" height="25" fill="url(#casing)" stroke="#fff" stroke-width="1.5" rx="6"/><path d="M-29-6v12m6-12v12m46-12v12m6-12v12" stroke="#333" stroke-width="2.2"/></g>';
    for(let j=1;j<=n;j++){
      const bar=pts.slice(j-1,j+1);
      s+=line(bar,'#0a0a0a',10)+line(bar,'#eee',6)+line(bar,'#fff',1.4);
    }
    pts.forEach(([X,Y],j)=>{
      if(j===n)s+='<g opacity=".13">'+dot(X,Y,18,'#fff')+'</g>'+dot(X,Y,12,'#050505','#fff',1.4)+dot(X,Y,9.5,'url(#tipMetal)');
      else s+=dot(X,Y,j?8.5:10,'#0a0a0a','#fff',3)+dot(X,Y,3.3,'#fff');
    });
    return s;
  }
  function routes(history,l,forecast,showAll=false,sampled=null){
    const past=sampled||history.slice(showAll?0:-24).map(z=>tip(z,l));
    let s='';
    if(forecast?.length>1)s+=line(forecast,'#aaa',2.4,'opacity=".8" stroke-dasharray="3.5 6.5"');
    if(past.length>1){
      // Draw the measured tip trail in short sections. Fading its oldest
      // parts keeps repeated passes readable even near a stationary target.
      const blocks=showAll?1:Math.min(10,past.length-1);
      for(let j=0;j<blocks;j++){
        const start=Math.floor((past.length-1)*j/blocks),stop=Math.floor((past.length-1)*(j+1)/blocks);
        const opacity=showAll ? .64 : .13+.79*(j+1)/blocks;
        const pts=past.slice(start,stop+1);
        s+='<g opacity="'+f(opacity)+'">'+line(pts,'#eee',2.5)+pts.slice(1).map((p,i)=>(start+i+1)%4===0?dot(...p,2.6,'#fff'):'').join('')+'</g>';
      }
    }
    return s;
  }
  function pose(z,l,other,u){
    let s=chain(other,l,true)+chain(z,l);
    if(Math.abs(u)>.05){
      const a=x(z[0]),sgn=Math.sign(u),b=a+sgn*(50+Math.min(103,105*Math.abs(u)/c.force));
      s+=line([[a+sgn*40,mid],[b,mid]],'#fff',3)+line([[b-sgn*6,mid-5],[b,mid],[b-sgn*6,mid+5]],'#fff',3);
    }
    return s;
  }
  // Keep the full cart at both stops. On phones, spend the surrounding
  // margin on magnification, letting outstretched links cross the edges.
  // No part of this transform depends on the current pose.
  function frame(width){
    const crop=c.live&&width>0?Math.max(0,Math.min(1,(610-width)/170)):0;
    const half=Math.ceil(Math.max(c.rail*unit+42,420-156*crop));
    return (420-half)+' 0 '+(2*half)+' 412';
  }
  return {background,tip,pose,routes,points,frame};
}
export function featured(c,plan){
  let score=-Infinity,index=0;
  for(let i=0;i<c.N;i++){
    const z=plan.states[i];let dx=0,dy=0;
    for(let j=1;j<=c.links;j++){dx+=Math.cos(z[j]);dy+=Math.sin(z[j]);}
    const s=(dy+.93*Math.abs(dx)) / c.links-.11*Math.abs(z[0]+.5*dx)-.2*Math.abs(i/c.N-.72);
    if(s>score){score=s;index=i;}
  }
  return index;
}
