// Unilateral end stops for the live plant. Each free-flight substep uses
// exactly the plant's integrator. During sustained contact the cart stays
// fixed and the rods evolve under gravity, inertia and the reaction.
const iterations=32;

function stop(plant,x){
  const d=x.length/2;
  if(x[d]===0)return;
  const r=plant.cartResponse(x),J=-x[d]/r[0];
  x[d]=0;
  for(let i=1;i<d;i++)x[d+i]+=J*r[i];
}

// A cart can hit and turn back within a step. The cubic Hermite path is
// used only to locate possible interior brackets. Confirm a crossing by
// integrating from x, never by modifying speeds along the cubic.
function crossing(plant,x,y,force,h,L){
  const d=x.length/2,c=h*x[d],end=h*y[d];
  if(Math.abs(x[0]+c/3)>L||Math.abs(y[0]-end/3)>L){
    const dx=y[0]-x[0],a=c+end-2*dx,b=3*dx-2*c-end;
    const disc=b*b-3*a*c;
    if(disc>0){
      const q=-b-(b<0?-1:1)*Math.sqrt(disc);
      const roots=a===0?[-c/(2*b)]:[q/(3*a),c/q].sort((u,v)=>u-v);
      for(const s of roots){
        if(s>0&&s<1&&Math.abs(x[0]+s*(c+s*(b+s*a)))>=L){
          const z=plant.step(x,force,s*h);
          if(Math.abs(z[0])>=L)return {side:Math.sign(z[0]),time:s*h};
        }
      }
    }
  }
  if(Math.abs(y[0])>L||(Math.abs(y[0])===L&&y[0]*y[d]>0)){
    return {side:Math.sign(y[0]),time:h};
  }
  return null;
}

export function advance(plant,state,force,dt,rail){
  const d=state.length/2,L=rail;
  if(!Number.isFinite(L)||L<=0||!Number.isFinite(dt)||dt<0||!Number.isFinite(force)||!state.every(Number.isFinite))
    throw RangeError('Check the rail, state, force and control interval.');
  let x=Array.from(state),contacts=0;
  // Only measurements or externally injected coordinate noise can start
  // outside. Neither the ordinary free step nor a forecast is clipped.
  if(Math.abs(x[0])>L){x[0]=Math.sign(x[0])*L;contacts++;}
  if(Math.abs(x[0])===L&&x[0]*x[d]>0){stop(plant,x);contacts=1;}
  const count=Math.max(1,Math.ceil(dt/plant.maxStep)),h=dt/count;
  for(let i=0;i<count;i++){
    let left=h;
    for(let event=0;left>0;event++){
      if(event>=12)throw RangeError('Rail encounters could not be resolved within one integration step.');
      if(Math.abs(x[0])===L&&x[d]===0){
        const side=Math.sign(x[0]);
        const atStart=side*plant.cartAcceleration(x,force);
        if(atStart>=0){
          const stuck=plant.heldStep(x,left);
          const atEnd=side*plant.cartAcceleration(stuck,force);
          if(atEnd>=0){
            if(atStart>0||atEnd>0)contacts=Math.max(contacts,1);
            x=stuck;break;
          }
          if(atStart>0){
            // Release at the first change to an inward free acceleration.
            let lo=0,hi=left;
            for(let j=0;j<iterations;j++){
              const t=(lo+hi)/2;
              if(side*plant.cartAcceleration(plant.heldStep(x,t),force)<0)hi=t;
              else lo=t;
            }
            contacts=Math.max(contacts,1);
            x=plant.heldStep(x,hi);left-=hi;continue;
          }
        }
      }
      const free=plant.step(x,force,left);
      const hit=crossing(plant,x,free,force,left,L);
      if(!hit){x=free;break;}
      let lo=0,hi=hit.time;
      for(let j=0;j<iterations;j++){
        const t=(lo+hi)/2;
        if(hit.side*plant.step(x,force,t)[0]>L)hi=t;
        else lo=t;
      }
      x=plant.step(x,force,hi);
      x[0]=hit.side*L;
      if(hit.side*x[d]>0)stop(plant,x);
      contacts++;left-=hi;
    }
  }
  return {state:x,contacts};
}
