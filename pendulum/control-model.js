// Smooth, single-shooting SQP for the nonlinear inverted pendulum.
// All states are absolute angles in radians. The archived swing is just a
// tracking reference. No archived state or torque is treated as feasible.
import {makePlant} from './plant.js';
import {solveQP} from '../solver/solve.js';

export const defaults={task:'swing', links:1, samples:100, seconds:9.9, tilt:0, target:0, velocity:0,
  force:24, slew:130, rail:1.25, speed:3, spin:7, effort:.018, smooth:.00055, trust:8,
  outer:10, inner:100, tolerance:.001, rho:.04, engine:'gpu', perStep:2,
  steps:50, horizon:0, seed:1024, mass:1.0001, length:1, drag:.00075,filter:true,strict:false,
  // Common across every chain. Position, angle, speed and angular-rate
  // process amplitudes are per square-root second. Instrument and motor
  // settings are per observation and held command, respectively.
  positionNoise:.000012,orientationNoise:.00018,stateNoise:.00027,angleNoise:.0009,
  cartSensor:.000027,angleSensor:.0006,speedSensor:.00024,rateSensor:.0018,inputNoise:.30,
  cartTol:.008,angleTol:.20,speedTol:.02,spinTol:.025,velocityWeight:1,effortWeight:1,slewWeight:1};
// The live example always starts hanging down. All bounds are physical,
// independent of the solver. Long chains are much more sensitive to shocks.
export function swingPreset(links=1){
  const L=links;
  if(!Number.isInteger(L)||L<1||L>7)throw RangeError('Choose one to seven links.');
  return {...defaults,task:'swing',links:L,tilt:0,target:0,seconds:9.9,samples:100,steps:119,
    horizon:22,perStep:1,inner:48,outer:7,force:[0,36,120,180,240,900,360,420][L],
    slew:[0,180,880,1320,1760,7200,2640,3600][L],rail:L===5?3.5:L>=4?2.5:1.5,
    speed:L>=4?18:L>1?9:4,spin:L>=4?16:L>1?13:8};
}
const zeros=n=>Array(n).fill(0);
const dot=(a,b)=>{let v=0;for(let i=0;i<a.length;i++)v+=a[i]*b[i];return v;};
const sub=(a,b)=>a.map((x,j)=>x-b[j]);
const clamp=(x,a,b)=>Math.min(b,Math.max(x,a));
const rad=Math.PI/180;
const pause=()=>new Promise(resolve=>setTimeout(resolve,0));
const normInf=v=>Math.max(...v.map(Math.abs));
const eps=1e-8;

// Finite horizon tracking LQR with an affine term for the discrete defect
// of the interpolated reference. The same gains stabilize the QP coordinates.
function gains(c){
  const {size:s,plant,dt,weights:w,terminal,ref,guide}=c;
  let P=w.map((v,i)=>w.map((_,j)=>i===j?v*terminal:0)), p=zeros(s);
  const gains=[], bias=[], tail=c.saveTail?[]:null;
  if(tail)tail[ref.length-1]=P.map(row=>row.slice());
  const steady=plant.linearize(ref.at(-1),0,dt);
  for(let k=ref.length-2;k>=0;k--){
    const {A,B,next}=k>=c.N?steady:plant.linearize(ref[k],guide[k],dt);
    const defect=sub(next,ref[k+1]);
    const pb=P.map(row=>dot(row,B)), y=P.map((row,i)=>p[i]+dot(row,defect));
    const R=c.effort*dt, h=R+dot(B,pb);
    const K=zeros(s);
    for(let i=0;i<s;i++)for(let j=0;j<s;j++)K[i]-=pb[j]*A[j][i]/h;
    const offset=-dot(B,y)/h;
    const pa=P.map(row=>{
      const out=zeros(s);
      for(let i=0;i<s;i++)for(let j=0;j<s;j++)out[j]+=row[i]*A[i][j];
      return out;
    });
    for(let i=0;i<s;i++){
      p[i]=0;
      for(let j=0;j<s;j++)p[i]+=A[j][i]*(y[j]+pb[j]*offset);
      for(let j=0;j<=i;j++){
        let a=i===j?w[i]*dt:0;
        for(let b=0;b<s;b++)a+=A[b][i]*pa[b][j];
        P[i][j]=P[j][i]=a-h*K[i]*K[j];
      }
    }
    gains[k]=K;bias[k]=offset;
    if(tail)tail[k]=P.map(row=>row.slice());
  }
  return {gains,bias,tail};
}
export function problem(options,archive){
  const c={...defaults,...options}, {links:L,samples,seconds,task}=c, d=L+1;
  const N=samples-1, dt=seconds/N, size=2*d;
  if(!Number.isInteger(samples)||samples<6||samples>512||!(dt>0))throw Error('Choose 6–512 samples and a positive duration.');
  if(!Number.isInteger(c.horizon)||c.horizon<0||c.horizon>511)throw RangeError('Use a whole look-ahead from 0 to 511 steps.');
  if(!Number.isInteger(c.steps)||c.steps<1||c.steps>1024)throw RangeError('Use 1–1024 applied steps.');
  c.H=Math.min(c.horizon||N,N);
  const plant=makePlant(L), target=[c.target,...Array(L).fill(Math.PI/2),...zeros(d)];
  const weights=[16,...Array(L).fill(100),3,...Array(L).fill(3)];
  const ref=[],guide=[];
  if(archive?.states){
    // Cubic Hermite pose resampling preserves the derivative and lifts angles
    // continuously. On the source grid use the actual samples, including u.
    const orig=archive.states,M=orig.length-1,T=archive.time.at(-1),h=T/M;
    if(orig[0].length!==size||archive.force.length<M)throw Error('Invalid trajectory dimensions.');
    const sum=[0];
    for(let i=0;i<M;i++)sum.push(sum[i]+archive.force[i]);
    const integral=s=>s>=M?sum[M]:sum[Math.floor(s)]+(s%1)*archive.force[Math.floor(s)];
    for(let k=0;k<N;k++){
      const t=k/N,s=k*M/N,i=Math.floor(s),a=s-i,b=1-a,r=orig[i],v=orig[i+1];
      const z=r.slice();
      for(let j=0;j<d;j++){
        const dx=v[j]-r[j],m=h*r[d+j],n=h*v[d+j];
        z[j]=r[j]+a*a*(3-2*a)*dx+a*b*(b*m-a*n);
        z[d+j]=(6*a*b*dx+b*(1-3*a)*m+a*(3*a-2)*n)*M/seconds;
      }
      z[0]+=c.target*t*t*(3-2*t);z[d]+=6*c.target*t*(1-t)/seconds;
      ref.push(z);guide.push(M===N?archive.force[k]:(integral((k+1)*M/N)-integral(s))*N/M);
    }
  }else {
    if(!archive||archive.angles[0].length!==L)throw Error('The swing guide does not match the selected link count.');
    const interp=(arr,t)=>{
      const x=clamp(t*(arr.length-1),0,arr.length-1),i=Math.min(arr.length-2,Math.floor(x));
      return arr[i]+(x-i)*(arr[i+1]-arr[i]);
    };
    const components=[archive.cart,...zeros(L).map((_,i)=>archive.angles.map(a=>a[i]))];
    const h=1/(archive.time.length-1);
    for(let k=0;k<N;k++){
      const t=k/N;
      const pos=components.map(a=>interp(a,t)), vel=components.map(a=>(interp(a,t+h)-interp(a,t-h))/(2*h*seconds));
      pos[0]+=c.target*t*t*(3-2*t);vel[0]+=6*c.target*t*(1-t)/seconds;
      ref.push([...pos,...vel]);guide.push(interp(archive.force,(k+.5)/N));
    }
  }
  // A tail of stationary targets allows a full-length horizon at every replan.
  for(let k=0;k<=N+Math.ceil(2/dt);k++){ref.push(target);guide.push(0);}
  const initial=[0,...Array(L).fill(-90*rad+c.tilt*rad),c.velocity,...zeros(L)];
  Object.assign(c,{N,dt,size,d,weights,terminal:1.5,plant,ref,guide,initial});
  Object.assign(c,gains(c));
  if(c.strict){
    c.costRef=ref.map(x=>x.map((v,i)=>i<d?v:0));
    c.penalties=[4,...Array(L).fill(24),4*c.velocityWeight,...Array(L).fill(2*c.velocityWeight)];
    c.actuation=.054*c.effortWeight;
    c.smoothing=.00110*c.slewWeight;
    c.box=[c.cartTol,...Array(L).fill(c.angleTol*rad),c.speedTol,...Array(L).fill(c.spinTol)];
  }
  refineGuide(c);
  // Extra hold steps repeat upright steady targets and their feedback.
  // Appending them after the backward pass keeps the nominal swing and
  // all of its gains independent of the requested run length.
  while(c.gains.length<c.steps+c.H){
    c.ref.push(target);
    if(c.center)c.center.push(target);
    c.guide.push(0);
    c.gains.push(c.gains[N]);
    c.bias.push(c.bias[N]);
  }
  return c;
}
function limited(c,u,prev){
  return clamp(u,Math.max(-c.force,prev-c.slew*c.dt),Math.min(c.force,prev+c.slew*c.dt));
}
export function violation(c,x){
  if(!x.every(Number.isFinite))return Infinity;
  return Math.max(0,Math.abs(x[0])-c.rail,Math.abs(x[c.d])-c.speed,normInf(x.slice(c.d+1))-c.spin);
}
function stateCost(c,x,k){
  let value=0;
  for(let j=0;j<c.size;j++)value+=(c.penalties??c.weights)[j]*(x[j]-(c.costRef??c.ref)[k][j])**2;
  return value;
}
// Simulate every candidate on the original nonlinear model. No state is
// clipped. A failed initial guess is never returned as a valid plan.
export function rollout(c,start,choose){
  const {N,dt,plant}=c,{state,prev,offset}=start;
  const states=[state],controls=[];
  let J=0,last=prev,peak=violation(c,state);
  if(peak>eps)return null;
  const inspect=c.strict?z=>{peak=Math.max(peak,violation(c,z));}:undefined;
  for(let k=0;k<N;k++){
    const x=states[k],u=limited(c,choose(x,k),last);
    if(!Number.isFinite(u))return null;
    const next=plant.step(x,u,dt,inspect);
    peak=Math.max(peak,violation(c,next),Math.abs(u)-c.force,Math.abs(u-last)/dt-c.slew);
    if(peak>eps)return null;
    // Open loop penalizes effort. Tracking MPC penalizes corrections
    // to the planned force. The physical limits always act on u and Δu.
    const du=u-(c.nominal?.controls[k+offset]??0);
    const lastDu=last-(c.nominal?.controls[k+offset-1]??0);
    J+=dt*(stateCost(c,x,k+offset)+(c.actuation??c.effort)*du*du+(c.smoothing??c.smooth)*((du-lastDu)/dt)**2);
    states.push(next);controls.push(u);last=u;
  }
  if(c.box){
    if(states[N].some((v,i)=>Math.abs(v-c.ref[N][i])>c.box[i]+eps))return null;
    if(Math.abs(last)/dt>c.slew+eps)return null;
    J+=c.smoothing*last*last/dt;
  }
  // In tracking mode the terminal quadratic approximates what remains
  // after the last window state. It replaces the open-loop end penalty.
  if(c.tail){
    const e=sub(states[N],c.ref[N+offset]);
    J+=dot(e,c.tail[N+offset].map(row=>dot(row,e)));
  }else J+=c.terminal*stateCost(c,states[N],N+offset);
  return Number.isFinite(J)?{states,controls,cost:J/2,peak,start}:null;
}
// Difficult swing guides can have a large integration defect. Re-center a
// linear tracking problem on its own state/force prediction a few times.
// These auxiliary trajectories never enter the accepted history. Preserve
// the original guide as the cost reference, even if initialization changes.
function refineGuide(c){
  const {initial,dt,N,plant}=c;
  const start={state:initial,prev:0,offset:0};
  let ref=c.ref.slice(),guide=c.guide.slice(),K=c.gains,bias=c.bias;
  const budget=Math.min(14,Math.floor(1600/N));
  for(let pass=0;pass<=budget;pass++){
    const test=rollout(c,start,(x,k)=>guide[k]+bias[k]+dot(K[k],sub(x,ref[k])));
    if(test){
      if(pass)Object.assign(c,{gains:K,bias,center:ref,guide,refinements:pass});
      return;
    }
    if(pass===budget)return;
    const predicted=[initial],inputs=[];
    for(let k=0;k<N;k++){
      const {A,B,next}=plant.linearize(ref[k],guide[k],dt),dx=sub(predicted[k],ref[k]);
      const du=dot(K[k],dx)+bias[k];
      inputs.push(guide[k]+du);
      const state=next.map((v,i)=>v+dot(A[i],dx)+B[i]*du);
      if(!(Math.abs(inputs[k])<1e5&&normInf(state)<1e3))return;
      predicted.push(state);
    }
    // Large force corrections benefit from damping on aggressive references.
    const fraction=normInf(c.guide)>500 ? .5 : 1;
    for(let k=0;k<N;k++){
      ref[k]=ref[k].map((v,i)=>v+fraction*(predicted[k][i]-v));
      guide[k]+=fraction*(inputs[k]-guide[k]);
    }
    const update=gains({...c,ref,guide});
    K=update.gains;bias=update.bias;
  }
}
export function seedPlan(c,start={state:c.initial,prev:0,offset:0},previous=null){
  const {offset:o}=start;
  const track=(x,k,scale=1)=>c.guide[o+k]+c.bias[o+k]+scale*dot(c.gains[o+k],sub(x,(c.center||c.ref)[o+k]));
  if(previous){
    // Shift by one sample, then extend from the nominal swing where
    // available. The new initial state is measured, not a forecast.
    const shifted=rollout(c,start,(x,k)=>{
      if(k+1<previous.controls.length)
        return previous.controls[k+1]+dot(c.gains[o+k],sub(x,previous.states[k+1]));
      if(c.nominal&&o+k<c.nominal.controls.length)
        return c.nominal.controls[o+k]+dot(c.gains[o+k],sub(x,c.nominal.states[o+k]));
      return track(x,k);
    });
    if(shifted)return {...shifted,seed:'shift'};
  }
  for(const scale of [1,.9,1.1,.7,.4,0]){
    const plan=rollout(c,start,(x,k)=>track(x,k,scale));
    if(plan)return {...plan,seed:'tracking'};
  }
  const coast=rollout(c,start,()=>0);
  if(coast&&!c.box)return {...coast,seed:'coast'};
  throw Error('No start passed every limit. Reset to the matched mesh, or adjust the duration, initial state and limits. This does not prove infeasibility.');
}

// Condense linearized dynamics into one feedback innovation per interval.
// δx₀=0, δu=Kδx+v. The lower triangular change from v to δu is invertible.
export function quadratic(c,plan){
  const {N:n,size,dt,plant}=c, {states,controls,start}=plan;
  let X=Array.from({length:size},()=>new Float64Array(n)), prev=new Float64Array(n);
  const P=new Float64Array(n*n),q=new Float64Array(n),A=[],l=[],u=[];
  const box=(row,x,bound)=>{
    // Divergent long-horizon sensitivities can erase all usable direction
    // information when building a single-precision normal matrix.
    if(row.some(v=>!Number.isFinite(v)||Math.abs(v)>1e12))
      throw Error('Ill-conditioned QP sensitivities. Use a shorter horizon, a closer guide or fewer links.');
    // Exact presolve for nominal QPs. For every ||v||∞ ≤ Δ, the
    // omitted row is satisfied by Hölder's inequality. Preserve every
    // physical bound in the independent nonlinear rollout and audit.
    if(c.box){
      let r=0;
      for(const v of row)r+=Math.abs(v);
      if(Math.abs(x)+1.00000001*c.trust*r<=bound)return;
    }
    A.push(row);l.push(-bound-x);u.push(bound-x);
  };
  function add(row,error,weight,k){
    for(let i=0;i<=k;i++){
      const v=weight*row[i]; if(v===0)continue;
      q[i]+=v*error;
      for(let j=0;j<=i;j++)P[i*n+j]+=v*row[j];
    }
  }
  for(let k=0;k<n;k++){
    const t=start.offset+k, x=states[k], f=controls[k];
    const {A:M,B}=plant.linearize(x,f,dt);
    const U=new Float64Array(n), K=c.gains[t];U[k]=1;
    for(let a=0;a<size;a++)for(let j=0;j<k;j++)U[j]+=K[a]*X[a][j];
    const diff=U.map((v,i)=>v-prev[i]), df=f-(k?controls[k-1]:start.prev);
    box(U,f,c.force);box(diff,df,c.slew*dt);
    const target=c.nominal?.controls[t]??0;
    const lastTarget=c.nominal?.controls[t-1]??0;
    add(U,f-target,(c.actuation??c.effort)*dt,k);add(diff,df-target+lastTarget,(c.smoothing??c.smooth)/dt,k);
    if(c.box&&k===n-1){box(U,f,c.slew*dt);add(U,f,c.smoothing/dt,k);}
    prev=U;
    X=M.map((row,i)=>{
      const out=new Float64Array(n);
      for(let a=0;a<size;a++)for(let j=0;j<k;j++)out[j]+=row[a]*X[a][j];
      for(let j=0;j<=k;j++)out[j]+=B[i]*U[j];
      return out;
    });
    const next=states[k+1];
    for(let a=0;a<size;a++){
      if(!c.tail||k!==n-1)add(X[a],next[a]-(c.costRef??c.ref)[t+1][a],(c.penalties??c.weights)[a]*(k===n-1?c.terminal:dt),k);
      if(c.box&&k===n-1)box(X[a],next[a]-c.ref[n][a],c.box[a]);
      if(a===0||a>=c.d)box(X[a],next[a],a===0?c.rail:a===c.d?c.speed:c.spin);
    }
  }
  if(c.tail){
    // Assemble X' S e and the lower triangle of X' S X for the same
    // terminal value used by the nonlinear rollout. X has size s × H.
    const S=c.tail[n+start.offset],e=sub(states[n],c.ref[n+start.offset]);
    for(let a=0;a<size;a++){
      const di=dot(S[a],e),row=new Float64Array(n);
      for(let b=0;b<size;b++)for(let i=0;i<n;i++)row[i]+=S[a][b]*X[b][i];
      for(let i=0;i<n;i++){
        q[i]+=X[a][i]*di;
        for(let j=0;j<=i;j++)P[i*n+j]+=X[a][i]*row[j];
      }
    }
  }
  for(let i=0;i<n;i++)for(let j=0;j<i;j++)P[j*n+i]=P[i*n+j];
  // Positive uniform rescaling keeps tiny time steps meaningful at loose tolerances.
  let scale=0;
  for(let i=0;i<n;i++)scale=Math.max(scale,P[i*n+i]);
  if(!(scale>0&&Number.isFinite(scale)))throw Error('Ill-conditioned linearization. Use a finer grid or a shorter horizon.');
  for(let i=0;i<P.length;i++)P[i]/=scale;
  for(let i=0;i<n;i++)q[i]/=scale;
  return {P,q,A,l,u,lb:Array(n).fill(-c.trust),ub:Array(n).fill(c.trust),x0:zeros(n)};
}
export function tryStep(c,plan,v,alpha){
  return rollout(c,plan.start,(x,k)=>plan.controls[k]+alpha*v[k]+dot(c.gains[plan.start.offset+k],sub(x,plan.states[k])));
}
export async function optimize(c,seed,budget,{solve=solveQP,signal,notify=()=>{},rolling=false}={}){
  const history=[seed.cost], attempts=[];
  let best=seed, reason='SQP budget reached';
  for(let i=0;i<budget;i++){
    signal?.throwIfAborted();
    notify({i,best,history,attempts});
    // Worker dispatch yields to the UI on every QP. Avoid a second
    // timer yield in the live loop, where each millisecond matters.
    if(!rolling)await pause();
    signal?.throwIfAborted();
    let basis=c,qp;
    try{qp=quadratic(c,best);}
    catch(e){
      if(!rolling||!e.message.startsWith('Ill-conditioned'))throw e;
      // The nominal gains may become a poor change of coordinates after
      // a large model change. Rebase on this exact feasible forecast once.
      const local=gains({...c,ref:best.states,guide:best.controls,saveTail:false});
      const K=c.gains.slice();
      K.splice(best.start.offset,c.N,...local.gains);
      basis={...c,gains:K};
      qp=quadratic(basis,best);
    }
    const r=await solve(qp,{engine:c.engine,maxIterations:rolling?c.inner:(c.nominalCap??c.inner),tolerance:c.tolerance,rho:c.rho,signal});
    signal?.throwIfAborted();
    const info={rebased:basis!==c,backend:r.backend,kernel:r.kernel,execution:r.execution,readbacks:r.readbacks,adapter:r.adapter,software:r.software,inner:r.iterations,converged:r.converged,
      primal:r.primalResidual,dual:r.dualResidual,split:r.splitResidual,ms:r.elapsedMs,alpha:0,
      trace:r.history||[]};
    attempts.push(info);
    if(!r.x?.every(Number.isFinite)){reason='Nonfinite QP step rejected';break;}
    const cap=Math.min(1,c.trust/(normInf(r.x)||1));
    for(let a=cap;a>=cap/1024&&a>0;a/=2){
      const candidate=tryStep(basis,best,r.x,a);
      if(candidate&&candidate.cost<best.cost-1e-10*(1+best.cost)){
        best=candidate;history.push(best.cost);info.alpha=a;break;
      }
    }
    if(!info.alpha){reason='No feasible decrease found';break;}
    if(history.at(-2)-best.cost<=1e-7*(1+best.cost)){reason='Small objective change';break;}
  }
  return {best,history,attempts,reason};
}

export function trackingError(c,x,t,nominal){
  const reference=nominal?.states[t]??c.ref[t]??c.ref.at(-1);
  let angle=0;
  for(let i=1;i<c.d;i++)angle+=((x[i]-reference[i])/rad)**2;
  return Math.sqrt(angle/c.links);
}
export function metrics(c,path,nominal){
  const {states,controls}=path;
  const peak=a=>normInf(a);
  const errors=states.map((x,t)=>trackingError(c,x,t,nominal));
  return {rms:Math.sqrt(dot(errors,errors)/errors.length),end:errors.at(-1),
    cart:peak(states.map(x=>x[0])),speed:peak(states.map(x=>x[c.d])),spin:peak(states.map(x=>normInf(x.slice(c.d+1)))),
    force:peak(controls),slew:peak(controls.map((u,k)=>(u-(k?controls[k-1]:0))/c.dt))};
}
// Center the live problem on the verified nominal states and forces. For a
// long chain, a short-horizon regulator tracking the original (interpolated)
// guide directly may sacrifice the momentum needed several seconds later.
// Recompute stabilizing coordinates once per nominal plan. The residual
// objective and all limits remain in physical state and force coordinates.
export function trackingModel(c,initialPlan){
  const ref=c.ref.map((x,i)=>initialPlan.states[i]??x);
  const guide=ref.map((_,i)=>initialPlan.controls[i]??0);
  const affine=gains({...c,ref,guide,saveTail:true});
  return {...c,N:c.H,samples:c.H+1,nominal:initialPlan,ref,center:ref,guide,...affine,
    penalties:null,costRef:null,box:null,actuation:null,smoothing:null};
}

