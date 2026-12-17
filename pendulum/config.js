import {swingPreset,metrics} from './control-model.js';

export function preset(n,archive){
  const a=swingPreset(n),samples=archive.states.length;
  const seconds=archive.time.at(-1),dt=seconds/(samples-1);
  return {...a,strict:true,velocityWeight:n===3?3:1,cartTol:.002,angleTol:.05,speedTol:.005,spinTol:.005,samples,seconds,steps:samples-1+Math.round(2/dt),horizon:22,
    outer:5,nominalCap:384,inner:64,perStep:1,tolerance:.0005,trust:8,rho:.04,
    rail:+(2.10+.45*n).toFixed(2),speed:+(3+.75*n).toFixed(2),spin:+(6+.95*n).toFixed(2),
    force:22*n+5,slew:130*n,kick:[0,.16,.16,.12,.01,.01,.01,.01][n],hold:2};
}
const peak=x=>Math.max(0,...x.map(Math.abs)),sq=x=>x*x;
export function stats(c,plan){
  const {states,controls}=plan,n=controls.length;
  const avg=a=>Math.sqrt(a.reduce((sum,x)=>sum+x*x,0)/Math.max(1,a.length));
  const x=states.at(-1);
  return {...metrics(c,plan),rmsForce:avg(controls),rmsSpeed:avg(states.map(x=>x[c.d])),
    rmsSpin:avg(states.flatMap(x=>x.slice(c.d+1))),effort:c.dt*controls.reduce((sum,f)=>sum+sq(f),0),
    position:Math.abs(x[0]-c.target),maxAngle:peak(x.slice(1,c.d).map(v=>v-Math.PI/2))*180/Math.PI,
    lastSpeed:Math.abs(x[c.d]),lastSpin:peak(x.slice(c.d+1)),n};
}

// Independently reconstruct the entire nominal path, including checkpoints
// within intervals and the return to zero input. The refined-step diagnostic
// compares two integrations of each local interval from the same state.
export function audit(c,plan){
  const {states,controls}=plan;
  if(states.length!==c.N+1||controls.length!==c.N||!states.every(x=>x.length===c.size&&x.every(Number.isFinite))||!controls.every(Number.isFinite))throw Error('Incomplete or nonfinite plan.');
  const delta=(a,b)=>peak(a.map((v,j)=>v-b[j]));
  let defect=delta(c.initial,states[0]),cart=0,speed=0,spin=0,checks=0,angleStep=0,refined=0;
  function scan(x){
    cart=Math.max(cart,Math.abs(x[0]));speed=Math.max(speed,Math.abs(x[c.d]));spin=Math.max(spin,peak(x.slice(c.d+1)));checks++;
  }
  scan(states[0]);
  for(let k=0;k<c.N;k++){
    const x=states[k],u=controls[k],next=c.plant.step(x,u,c.dt,scan);
    defect=Math.max(defect,delta(next,states[k+1]));
    angleStep=Math.max(angleStep,delta(x.slice(1,c.d),next.slice(1,c.d)));
    // Twice as many RK4 substeps, independent of the sampling period.
    let finer=x;
    const count=2*Math.ceil(c.dt/.02);
    for(let j=0;j<count;j++)finer=c.plant.step(finer,u,c.dt/count);
    refined=Math.max(refined,delta(next,finer));
  }
  const s=stats(c,plan),slew=Math.max(s.slew,Math.abs(controls.at(-1))/c.dt);
  const rows=[
    ['Peak cart travel',cart,c.rail,'m'],['Peak cart speed',speed,c.speed,'m/s'],
    ['Peak joint rate',spin,c.spin,'rad/s'],['Peak force',s.force,c.force,'N'],
    ['Peak force rate',slew,c.slew,'N/s'],
    ['Per-step rotation',angleStep,c.spin*c.dt,'rad'],
    ['End position error',s.position,c.cartTol,'m'],['End angle error',s.maxAngle,c.angleTol,'°'],
    ['End cart speed',s.lastSpeed,c.speedTol,'m/s'],['End joint rate',s.lastSpin,c.spinTol,'rad/s'],
    ['Discrete dynamics',defect,1e-8,'max abs.']
  ].map(([name,value,bound,unit],i)=>({name,value,bound,unit,pass:value<=bound+(i===10?0:1e-8)}));
  return {rows,pass:rows.every(r=>r.pass),checks,defect,refined,angleStep,stats:{...s,slew,cart,speed,spin}};
}
