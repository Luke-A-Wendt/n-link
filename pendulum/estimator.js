// The observer has access only to the known start, a nominal model, actuator
// readback and noisy instrument channels. Units here are SI, angles in radians.
import {makePlant} from './plant.js';
const rad=Math.PI/180;
// Configuration angles are in degrees. The numerical plant and both
// estimators use radians. Only process diffusion is time-scaled.
export function noiseProfile(c){
  const process=c.initial.map((_,i)=>i===0?c.positionNoise:i<c.d?c.orientationNoise*rad:i===c.d?c.stateNoise:c.angleNoise*rad);
  const sensor=c.initial.map((_,i)=>i===0?c.cartSensor:i<c.d?c.angleSensor*rad:i===c.d?c.speedSensor:c.rateSensor*rad);
  if(![...process,...sensor,c.inputNoise].every(v=>v>=0&&Number.isFinite(v)))
    throw RangeError('Noise scales must be finite and nonnegative.');
  return {process,sensor,input:c.inputNoise,filter:c.filter!==false};
}
// Finite-horizon planner uses constant settings, with the step deviation
// shared by the simulated plant and the observer covariance.
export function noiseScales(c){
  const {process,sensor}=noiseProfile(c);
  return {process:process.map(a=>a*Math.sqrt(c.dt)),sensor,input:c.inputNoise};
}
export function observer({plant,initial,dt,links,filter=true},scales){
  const {sensor,process}=scales, nx=initial.length, n=nx+3;
  const R=sensor.map(a=>a*a), Q=process.map(a=>a*a+1e-16);
  const P=new Float64Array(n*n), AP=new Float64Array(n*n), gain=new Float64Array(n);
  const lo=[.25,.25,0],hi=[3,3,10],sigma=[.05,.03,.08];
  for(let j=0;j<3;j++)P[(nx+j)*(n+1)]=sigma[j]**2;
  let estimate=initial.slice(), parameters=[1,1,0];
  const make=([massScale,lengthScale,drag])=>makePlant(links,{massScale,lengthScale,drag});
  return (measurement,force)=>{
    if(measurement.length!==nx||!measurement.every(Number.isFinite))
      throw RangeError('Invalid instrument reading.');
    if(!filter){
      const prediction=plant.step(estimate,force,dt);
      estimate=measurement.slice();
      return {estimate,innovation:measurement.map((x,i)=>x-prediction[i]),inflated:0};
    }
    const model=make(parameters), {A,next}=model.linearize(estimate,force,dt);
    for(let k=0;k<3;k++){
      const shifted=parameters.slice(),h=1e-5;
      shifted[k]+=h;
      const trial=make(shifted).step(estimate,force,dt);
      for(let i=0;i<nx;i++)A[i].push((trial[i]-next[i])/h);
      const row=new Float64Array(n);row[nx+k]=1;A.push(row);
    }
    const innovation=measurement.map((v,i)=>v-next[i]);
    // Propagate covariance as A P A' + Q. No input uncertainty term is
    // needed because the applied force is read back after saturation.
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
    // Detect a possible cart push from the speed innovation alone.
    // Neither its magnitude nor its timing is provided to the observer.
    const v=links+1, variance=P[v*n+v]+R[v], e2=innovation[v]**2;
    const inflated=e2>16*variance?1:0;
    if(inflated)P[v*n+v]+=e2/4-variance;
    estimate=next.concat(parameters);
    for(let k=0;k<nx;k++){
      const s=P[k*n+k]+R[k], delta=measurement[k]-estimate[k];
      if(!(s>0)){estimate[k]=measurement[k];continue;}
      for(let i=0;i<n;i++){
        gain[i]=P[i*n+k]/s;
        estimate[i]+=gain[i]*delta;
      }
      // Scalar Joseph update, using the old pivot row until the end.
      // The k-th row simplifies exactly to R_k * gain^T.
      for(let i=0;i<n;i++)if(i!==k)for(let j=0;j<=i;j++)if(j!==k){
        const v=P[i*n+j]-gain[i]*P[k*n+j]-P[i*n+k]*gain[j]+s*gain[i]*gain[j];
        P[i*n+j]=P[j*n+i]=i===j?Math.max(0,v):v;
      }
      for(let i=0;i<n;i++)P[i*n+k]=P[k*n+i]=R[k]*gain[i];
      if(!R[k])estimate[k]=measurement[k];
    }
    // Account for cross-correlations when a parameter estimate hits a
    // physical bound. Clipping drag in isolation also biases the inferred mass.
    for(let k=0;k<3;k++){
      const j=nx+k, v=P[j*n+j], delta=Math.min(hi[k],Math.max(lo[k],estimate[j]))-estimate[j];
      if(delta&&v>0)for(let i=0;i<n;i++)estimate[i]+=delta*P[i*n+j]/v;
    }
    if(!estimate.every(Number.isFinite))throw Error('State observer diverged.');
    parameters=estimate.slice(nx).map((p,i)=>Math.min(hi[i],Math.max(lo[i],p)));
    estimate=estimate.slice(0,nx).map((v,i)=>R[i]?v:measurement[i]);
    return {estimate,innovation,inflated,parameters,model:make(parameters)};
  };
}
