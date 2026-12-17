// Causal, continuously retunable observer for the live control room.
// x = [position, absolute angles, cart velocity, absolute angular rates].
// All inputs use SI units. The controller observes the applied force readback,
// impulse schedules and instruments, never a reference to the simulated plant.
import {makePlant} from './plant.js';
import {advance} from './contact.js';

const prior=[.05,.03,.08], minimum=[.25,.25,0], maximum=[3,3,10];
const bounded=(p,i)=>Math.min(maximum[i],Math.max(minimum[i],p));
const vector=(v,n)=>v?.length===n&&v.every(Number.isFinite);
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));

export function instruments(c){
  const {initial,links,dt}=c, nx=2*(links+1), n=nx+3;
  const P=new Float64Array(n*n), AP=new Float64Array(n*n), gain=new Float64Array(n);
  const make=([massScale,lengthScale,drag])=>makePlant(links,{massScale,lengthScale,drag});
  if(!(dt>0&&Number.isFinite(dt)))throw RangeError('Invalid observation interval.');
  let estimate,parameters,model,filtering=true;
  function reset(state=initial,params=[1,1,0]){
    if(!vector(state,nx)||!vector(params,3))throw RangeError('Invalid estimator initialization.');
    estimate=Array.from(state);parameters=Array.from(params,bounded);model=make(parameters);
    P.fill(0);
    for(let j=0;j<3;j++)P[(nx+j)*(n+1)]=prior[j]**2;
    filtering=true;
  }
  reset();

  function observe(measurement,force,levels,events=[]){
    const {sensor,process,input=0,filter=c.filter!==false,observer=false}=levels;
    // The observation matrix selects the leading m coordinates. In
    // position-only mode even a contact fallback has no velocity readout.
    const m=observer?links+1:nx;
    if(!vector(measurement,m)||!Number.isFinite(force))throw RangeError('Invalid measurement dimension or nonfinite reading.');
    if(!vector(sensor,nx)||!vector(process,nx)||sensor.some(x=>x<0)||process.some(x=>x<0)||!Number.isFinite(input)||input<0)
      throw RangeError('Provide one finite nonnegative standard deviation per instrument and per state.');
    if(events.some(e=>!Number.isFinite(e.at)||e.at<0||e.at>dt+1e-10))throw RangeError('Impulse outside the measurement interval.');
    if(events.length>1)events=events.slice().sort((a,b)=>a.at-b.at);
    const y=Array.from(measurement),R=Array.from(sensor.slice(0,m),v=>v*v), Q=Array.from(process,v=>dt*v*v+1e-16);
    // Freezing parameter adaptation is independent of estimating rates.
    if(!filter||!filtering){
      parameters=[1,1,0];model=make(parameters);
      for(let j=nx;j<n;j++){
        for(let i=0;i<n;i++)P[i*n+j]=P[j*n+i]=0;
        if(filter)P[j*(n+1)]=prior[j-nx]**2;
      }
    }
    // For a retuned sensor, its variance applies at this measurement. Input
    // uncertainty has already been resolved by the applied force readback.
    const transition=(plant,x)=>{
      let t=0,contacts=0;
      function flow(until){
        if(until>t||Math.abs(x[0])>=c.rail){
          const r=advance(plant,x,force,until-t,c.rail);
          x=r.state;contacts+=r.contacts;t=until;
        }
      }
      for(const e of events){
        flow(Math.min(dt,e.at));
        x=plant.impulse(x,e);
      }
      flow(dt);
      return {state:x,contacts};
    };
    const {state:next,contacts}=transition(model,estimate);
    const innovation=y.map((v,i)=>v-next[i]);
    // The instant of wall impact is nonsmooth. Re-anchor the estimate to the
    // instruments for that sample. Never modify the physical trajectory.
    function anchor(reason){
      const state=y.slice();
      for(let i=m;i<nx;i++)state.push(Number.isFinite(next[i])?next[i]:estimate[i]);
      reset(state,filter?parameters:[1,1,0]);
      for(let i=0;i<m;i++)P[i*(n+1)]=R[i];
      // A collision breaks the smooth tangent. Retain propagated rates
      // and reopen uncertainty for correction by the next position packet.
      for(let i=m;i<nx;i++)P[i*(n+1)]=.05**2+2*R[i-m]/(dt*dt)+Q[i];
      filtering=filter;
      return {estimate:estimate.slice(),parameters:parameters.slice(),model,innovation,contacts,refreshed:false,filtered:false,reason};
    }
    if(!filter&&!observer)return anchor('raw');
    if(!filtering&&filter&&!observer)return anchor('enabled');
    filtering=filter;
    if(contacts)return anchor('contact');
    if(!next.every(Number.isFinite))return anchor('prediction');

    let A;
    if(!events.length)A=model.linearize(estimate,force,dt).A;
    else{
      // Differentiate the complete split integration + impulse update. This
      // includes the configuration dependence of the mass matrix and tip arm.
      A=Array.from({length:nx},()=>new Array(nx));
      for(let j=0;j<nx;j++){
        const trial=estimate.slice(),eps=1e-6;
        trial[j]+=eps;
        const shifted=transition(model,trial);
        if(shifted.contacts)return anchor('contact');
        for(let i=0;i<nx;i++)A[i][j]=(shifted.state[i]-next[i])/eps;
      }
    }
    for(let j=0;j<3;j++){
      if(!filter){
        for(let i=0;i<nx;i++)A[i][nx+j]=0;
        const identity=new Float64Array(n);identity[nx+j]=1;A.push(identity);
        continue;
      }
      // Avoid changing the chosen RK4 substep count when changing a parameter
      // very slightly. When possible perturb length upwards and drag downwards.
      const trial=parameters.slice(),eps=j===2&&trial[j]>=1e-5?-1e-5:1e-5;
      trial[j]+=eps;
      const shifted=transition(make(trial),estimate);
      if(shifted.contacts)return anchor('contact');
      for(let i=0;i<nx;i++)A[i][nx+j]=(shifted.state[i]-next[i])/eps;
      const identity=new Float64Array(n);identity[nx+j]=1;A.push(identity);
    }
    // Prior is block-augmented by mass, length and cart drag.
    AP.fill(0);
    for(let i=0;i<n;i++)for(let k=0;k<n;k++){
      const a=A[i][k];
      for(let j=0;j<n;j++)AP[i*n+j]+=a*P[k*n+j];
    }
    for(let i=0;i<n;i++)for(let j=0;j<=i;j++){
      let v=0;
      for(let k=0;k<n;k++)v+=AP[i*n+k]*A[j][k];
      P[i*n+j]=P[j*n+i]=i===j?Math.max(0,v)+(Q[i]??0):v;
    }
    // After a long hold an abrupt model adjustment can exceed the very small
    // parameter covariance. Admit an independent jump in the three parameters
    // at the PREVIOUS tick and propagate it through the augmented Jacobian.
    const refreshed=innovation.some((r,i)=>r*r>49*(P[i*(n+1)]+R[i]));
    if(refreshed){
      for(let k=0;filter&&k<3;k++){
        const variance=4*prior[k]**2;
        for(let i=0;i<n;i++)for(let j=0;j<=i;j++){
          const v=P[i*n+j]+variance*A[i][nx+k]*A[j][nx+k];
          P[i*n+j]=P[j*n+i]=v;
        }
      }
      // Unmodelled impulses or very large changes can still be inconsistent
      // with the relaxed prediction. Reopen those state channels individually.
      for(let i=0;i<m;i++){
        const d=i*(n+1);
        if(innovation[i]**2>49*(P[d]+R[i]))P[d]+=innovation[i]**2/4;
      }
    }

    const xi=next.concat(parameters);
    for(let k=0;k<m;k++){
      const s=P[k*n+k]+R[k],delta=y[k]-xi[k];
      if(!(s>0&&Number.isFinite(s)))return anchor('covariance');
      for(let i=0;i<n;i++){
        gain[i]=P[i*n+k]/s;
        xi[i]+=gain[i]*delta;
      }
      // Scalar Joseph update. The pivot column has a simplified exact form.
      for(let i=0;i<n;i++)if(i!==k)for(let j=0;j<=i;j++)if(j!==k){
        const v=P[i*n+j]-gain[i]*P[k*n+j]-P[i*n+k]*gain[j]+s*gain[i]*gain[j];
        P[i*n+j]=P[j*n+i]=i===j?Math.max(0,v):v;
      }
      for(let i=0;i<n;i++)P[i*n+k]=P[k*n+i]=R[k]*gain[i];
    }
    for(let k=0;k<3;k++){
      const j=nx+k,d=P[j*n+j],delta=bounded(xi[j],k)-xi[j];
      if(delta&&d>1e-30)for(let i=0;i<n;i++)xi[i]+=delta*P[i*n+j]/d;
    }
    if(!xi.every(Number.isFinite)||!P.every(Number.isFinite))return anchor('covariance');
    parameters=xi.slice(nx).map(bounded);
    // Consistency guard on the estimate only. Zero variance is an exact
    // readout and the use of raw data below avoids last-bit roundoff.
    estimate=xi.slice(0,nx).map((v,i)=>i>=m?v:R[i]?clamp(v,y[i]-6*sensor[i],y[i]+6*sensor[i]):y[i]);
    model=make(parameters);
    return {estimate:estimate.slice(),parameters:parameters.slice(),model,innovation,contacts,refreshed,filtered:true};
  }
  return {observe,reset};
}
