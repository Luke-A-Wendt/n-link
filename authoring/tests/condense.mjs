// Independent batch check of the live worker QP. Run from the site root
// with node authoring/tests/condense.mjs. No solver or browser is needed.
import assert from 'node:assert/strict';
import {configuration} from '../../pendulum/continuous.js';
import {swingPlanner} from '../../pendulum/swing.js';

const seq=(n,fn)=>Array.from({length:n},(_,i)=>fn(i));
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
let seed=0x31415926;
const random=()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**31)-1;
let worst=0,checks=0;
function close(label,a,b){
  const error=Math.abs(a-b)/Math.max(1,Math.abs(b));
  assert(error<1e-9,`${label} expected ${b}, got ${a}`);
  worst=Math.max(worst,error);
  checks++;
}

// Stack [du_1, dx_2, du_2, dx_3, ..., du_{N-1}, dx_N]. Command zero
// is fixed, so dx_1 = 0. H is the diagonal of the uncondensed Hessian.
// The increment regularizer contributes curvature, never a linear term.
function batch(c,z){
  const {d,size:s,N,plant,dt}=c,R=.002/c.links;
  const g=[],H=[],steps=[];
  for(let t=1;t<N;t++){
    steps.push(plant.linearize(z.states[t],z.controls[t],dt));
    g.push(R*z.controls[t]);
    H.push(R+.0002);
    const final=t+1===N;
    z.states[t+1].forEach((value,j)=>{
      const angle=j>0&&j<d;
      const error=angle?Math.atan2(-Math.cos(value),Math.sin(value)):value;
      const weight=(j===0 ? .5 : angle ? 1 : j===d ? .05 : .04)*(final?(j<d?8:32):1);
      const limit=j===0 ? c.rail-.25 : angle ? Infinity : j===d ? .8*c.speed : .9*c.spin;
      const excess=Math.max(0,Math.abs(error)-limit);
      const penalty=(j===0?32:3.2)*(final?8:1);
      g.push(weight*error+penalty*Math.sign(error)*excess);
      H.push(weight+(excess>0?penalty:0));
    });
  }
  // Open-loop sensitivities for unit force pulses, including the full
  // tail even when only the first few innovations go to the worker.
  const columns=seq(N-1,j=>{
    let dx=Array(s).fill(0);
    const column=[];
    steps.forEach(({A,B},i)=>{
      const du=+(i===j);
      dx=A.map((row,k)=>dot(row,dx)+B[k]*du);
      column.push(du,...dx);
    });
    return column;
  });

  // A unit innovation at time t leaves all earlier forces fixed and
  // minimizes quadratic energy over later force perturbations. Project
  // away the span of later pulses in the H inner product. This reverse
  // Gram-Schmidt construction needs neither gains nor a Riccati recursion.
  const inner=(a,b)=>a.reduce((sum,x,k)=>sum+H[k]*x*b[k],0);
  const pivots=[];
  for(let i=columns.length-1;i>=0;i--){
    const a=columns[i];
    for(let pass=0;pass<2;pass++)for(let j=i+1;j<columns.length;j++){
      const b=columns[j],p=inner(a,b)/pivots[j];
      for(let k=0;k<a.length;k++)a[k]-=p*b[k];
    }
    pivots[i]=inner(a,a);
    assert(pivots[i]>0);
  }
  return {columns,pivots,g,inner};
}

function verify(c,z,windows){
  const {columns,pivots,g,inner}=batch(c,z);
  const stride=c.size+1,planner=swingPlanner(c);
  for(const m of windows){
    const {qp}=planner.prepare(c.plant,z,m,0);
    const {P,q,A,l,u,lb,ub}=qp;
    const scale=Math.max(...pivots.slice(0,m));
    const basis=columns.slice(0,m);
    assert.deepEqual([P.length,q.length,A.length,l.length,u.length,lb.length,ub.length],
      [m*m,m,3*m,3*m,3*m,m,m]);
    for(let i=0;i<m;i++){
      close('gradient',q[i],dot(g,basis[i])/scale);
      close('trust lower',lb[i],-c.trust);
      close('trust upper',ub[i],c.trust);
      for(let j=0;j<m;j++)close('Hessian',P[i*m+j],i===j?pivots[i]/scale:0);

      const k=i*stride,t=i+1;
      function checkRow(index,name,origin,limit,coefficient){
        // A forecast beyond the rail may only improve or maintain that
        // violation. Zero remains feasible at every linearization.
        assert.equal(A[index].length,m);
        close(name+' lower',l[index],-Math.max(limit,-origin)-origin);
        close(name+' upper',u[index], Math.max(limit, origin)-origin);
        for(let j=0;j<m;j++)close(name,A[index][j],coefficient(basis[j]));
      }
      checkRow(3*i,'force',z.controls[t],c.force,b=>b[k]);
      checkRow(3*i+1,'slew',z.controls[t]-z.controls[t-1],c.dt*c.slew,
        b=>b[k]-(i===0?0:b[k-stride]));
      checkRow(3*i+2,'rail',z.states[t+1][0],c.rail,b=>b[k+1]);
    }
    // Compare the two terms separately to catch cancellation, wrong
    // objective normalization and mistakes in the factor of one half.
    for(let trial=0;trial<8;trial++){
      const v=seq(m,()=>random()*c.trust);
      const delta=seq(g.length,k=>v.reduce((sum,x,j)=>sum+x*basis[j][k],0));
      const Pv=seq(m,i=>dot(P.subarray(i*m,(i+1)*m),v));
      close('linear cost',dot(q,v),dot(g,delta)/scale);
      close('quadratic cost',dot(v,Pv)/2,inner(delta,delta)/(2*scale));
    }
  }
}

// Exercise both sides of the rail relaxation, nonzero prior commands,
// lifted angles, active soft limits, and windows with and without a tail.
for(let n=1;n<=7;n++){
  const {c}=configuration(n,n%2?10:20);
  c.N=12;
  const sign=(-1)**n;
  const x=c.initial.map(()=>random());
  x[0]=sign*(c.rail-.05);
  x[c.d]=sign*.98*c.speed;
  x[1]+=sign*4*Math.PI;
  if(n<=2)x[c.d+1]=-sign*1.1*c.spin;
  const states=[x],controls=seq(c.N,i=>sign*5*Math.cos(i*.8));
  for(const u of controls)states.push(c.plant.step(states.at(-1),u,c.dt));
  assert(states.slice(2).some(y=>sign*y[0]>c.rail));
  verify(c,{states,controls},[1,5,c.N-1]);
}
const {c}=configuration(4,10);
c.seed=1024;
const z=swingPlanner(c).plan(c.plant,c.initial,0,null);
verify(c,z,[22]);
console.log('Condensed MPC objective and constraints passed for 1–7 links.',
  checks,'checks, worst scaled residual',worst.toExponential(3));
