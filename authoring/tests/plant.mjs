// Independent checks of the cart and serial pendulum. Run with
// node authoring/tests/plant.mjs from the extracted site root.
import assert from 'node:assert/strict';
import {makePlant} from '../../pendulum/plant.js';

const g=9.81, pi=Math.PI, maxima={}, counts={};
function check(name,err,tol){
  const abs=Math.abs(err);
  assert(abs<=tol, name+' residual '+err+' exceeds '+tol);
  maxima[name]=Math.max(maxima[name]||0,abs);
  counts[name]=(counts[name]||0)+1;
}

// Build energy, horizontal momentum and virtual-work equations by walking
// down the chain in Cartesian space. No pairwise mass-matrix formulas,
// production Jacobians or internal acceleration routine are used here.
function physical(x,{massScale:m,lengthScale:l,drag:b},u=0,a=null){
  const d=x.length/2, I=m*l*l;
  let vx=x[d],vy=0,y=0,energy=vx*vx/2,momentum=vx;
  let ax=a?.[0]||0,ay=0;
  const residual=[ax-u+b*vx], tangents=[];
  for(let i=1;i<d;i++){
    const c=Math.cos(x[i]),s=Math.sin(x[i]),w=x[i+d],alpha=a?.[i]||0;
    y+=l*s;
    vx-=l*w*s;vy+=l*w*c;
    energy+=m*((vx*vx+vy*vy)/2+g*y)+I*w*w/2;
    momentum+=m*vx;
    ax-=l*(alpha*s+w*w*c);ay+=l*(alpha*c-w*w*s);
    residual[0]+=m*ax;
    tangents.push([-l*s,l*c]);residual.push(I*alpha);
    for(const [j,[dx,dy]] of tangents.entries()){
      residual[j+1]+=m*(ax*dx+(ay+g)*dy);
    }
  }
  return {energy,momentum,residual};
}

function forceBalance(plant,x,params,u){
  const d=x.length/2, h=1e-4;
  // Forward derivative of velocity, with the common offset removed first.
  const states=[1,2,3,4].map(i=>plant.step(x,u,i*h));
  const a=x.slice(d).map((v,i)=>[48,-36,16,-3].reduce(
    (sum,c,j)=>sum+c*(states[j][i+d]-v),0)/(12*h));
  const {residual}=physical(x,params,u,a);
  for (const r of residual)check('force balance',r,2e-8);
}

function jacobians(plant,x,u,h){
  const {next,A,B}=plant.linearize(x,u,h);
  assert.deepEqual(next,plant.step(x,u,h));
  const z=[...x,u];
  for(const [j,value] of z.entries()){
    const delta=2e-5*Math.max(1,Math.abs(value));
    const step=multiple=>{
      const v=z.slice();v[j]+=delta*multiple;
      return plant.step(v.slice(0,-1),v.at(-1),h);
    };
    const [l2,l1,r1,r2]=[-2,-1,1,2].map(step);
    for(let i=0;i<x.length;i++){
      const fd=(8*(r1[i]-l1[i])-(r2[i]-l2[i]))/(12*delta);
      check('discrete Jacobian',fd-(j===x.length?B[i]:A[i][j]),2e-8);
    }
  }
}

function energyAndMomentum(plant,x,params,mode){
  const d=x.length/2,dt=.001,start=physical(x,params);
  let work=0,impulse=0;
  for(let j=0;j<500;j++){
    const u=mode==='free' ? 0 : (j<250?3.5:-1.2);
    const mid=plant.step(x,u,dt/2),next=plant.step(x,u,dt);
    // Integrated drag loss from Simpson quadrature. Work by the held
    // motor force is exactly u times the horizontal displacement.
    const displacement=next[0]-x[0];
    const loss=params.drag*dt/6*(x[d]**2+4*mid[d]**2+next[d]**2);
    work+=u*displacement-loss;
    impulse+=u*dt-params.drag*displacement;
    x=next;
  }
  const end=physical(x,params);
  check(mode+' energy',end.energy-start.energy-work,2e-7);
  check(mode+' momentum',end.momentum-start.momentum-impulse,2e-8);
}

const nominal={massScale:1,lengthScale:1,drag:0};
const perturbed={massScale:1.24,lengthScale:.79,drag:.31};
for(let n=1;n<=7;n++){
  const d=n+1;
  // At 100 ms, small length mismatches must not change the number
  // of RK4 stages. Above the 0.90 m cutoff expect five substeps.
  for(const [lengthScale,steps] of [[.79,6],[.9,5],[.99999,5],[1,5],[1.00001,5],[1.3,5]]){
    const plant=makePlant(n,{lengthScale});
    const x=Array.from({length:2*d},(_,i)=>.65*Math.sin(.9*i));
    const y=plant.step(x,2.2,.1);
    let z=x;
    for(let j=0;j<steps;j++)z=plant.step(z,2.2,.1/steps);
    for(let i=0;i<x.length;i++)check('substep rule',z[i]-y[i],2e-14);
  }
  for(const params of [nominal,perturbed]){
    const plant=makePlant(n,params);
    const hanging=[0,...Array(n).fill(-pi/2),...Array(d).fill(0)];
    const upright=[0,...Array(n).fill(pi/2),...Array(d).fill(0)];
    const extra=physical(upright,params).energy-physical(hanging,params).energy;
    check('energy rise',extra-g*params.massScale*params.lengthScale*n*(n+1),1e-11);
    for(const x of [hanging,upright]){
      assert.deepEqual(plant.step(x,0,.1),x);
      jacobians(plant,x,0,.1);
    }
    const x=[.38,...Array.from({length:n},(_,i)=>-.9+1.1*Math.sin(i+1)),
      .47,...Array.from({length:n},(_,i)=>1.45*Math.cos(2.2*i))];
    const lifted=x.map((v,i)=>v+(i===0?1.6:i<=n?2*pi*(-1)**i:0));
    const y=plant.step(x,4.7,.083),z=plant.step(lifted,4.7,.083);
    for(let i=0;i<x.length;i++)check('coordinate shift',z[i]-y[i]-lifted[i]+x[i],2e-12);
    jacobians(plant,x,4.7,.083);
    forceBalance(plant,x,params,4.7);
    if(!params.drag)energyAndMomentum(plant,x,params,'free');
    energyAndMomentum(plant,x,params,params.drag?'drag':'driven');
  }
}
console.log('Mechanics checks passed for 1–7 links. Worst absolute residuals');
for(const [key,v] of Object.entries(maxima))console.log(key,v.toExponential(4),'in',counts[key],'checks');
