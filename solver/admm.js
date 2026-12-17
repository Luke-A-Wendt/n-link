import {measure,rowProduct} from './model.js';

// Fixed-shape dense examples use a worker-side Cholesky factorization once.
// Iterations apply the resulting affine map and a box projection on graphics.
function cholesky(a,n) {
  for (let j=0;j<n;j++) {
    for (let i=j;i<n;i++) {
      let v=a[i*n+j];
      for (let k=0;k<j;k++) v-=a[i*n+k]*a[j*n+k];
      if (i===j) {
        if (!(v>0)) throw Error('ADMM could not factor the quadratic system. Check convexity and coefficient scaling.');
        a[j*n+j]=Math.sqrt(v);
      } else a[i*n+j]=v/a[j*n+j];
    }
  }
  return rhs=>{
    for (let i=0;i<n;i++) {
      let v=rhs[i];for (let j=0;j<i;j++) v-=a[i*n+j]*rhs[j];rhs[i]=v/a[i*n+i];
    }
    for (let i=n-1;i>=0;i--) {
      let v=rhs[i];for (let j=i+1;j<n;j++) v-=a[j*n+i]*rhs[j];rhs[i]=v/a[i*n+i];
    }
    return rhs;
  };
}
export function prepareADMM(model,rho) {
  const {n,m,P,q,A,l,u,lb,ub,x0}=model;
  const h=n+m;
  // Normalize constraint rows; append I so the normal matrix is definite
  // even for an LP with a nontrivial null space and free variable bounds.
  const D=new Float32Array(h*n),bounds=new Float32Array(h*4),scales=new Float64Array(h);
  for(let r=0;r<h;r++) {
    const isVariable=r<n, row=r-n;
    let norm=0;
    if (!isVariable) for(let k=0;k<n;k++) norm+=A[row*n+k]**2;
    const scale=isVariable || norm===0 ? 1 : 1/Math.sqrt(norm);
    scales[r]=scale;
    if(isVariable) D[r*n+r]=1;
    else for(let k=0;k<n;k++) D[r*n+k]=A[row*n+k]*scale;
    const lo=(isVariable?lb[r]:l[row])*scale, hi=(isVariable?ub[r]:u[row])*scale;
    bounds[4*r]=lo===-Infinity ? -3e38 : lo;
    bounds[4*r+1]=hi===Infinity ? 3e38 : hi;
  }
  let objScale=0;
  for (const v of q) objScale=Math.max(objScale,Math.abs(v));
  for (const v of P) objScale=Math.max(objScale,Math.abs(v));
  if (!objScale) objScale=1;
  const H=Float64Array.from(P,v=>v/objScale);
  // Form only the lower triangle, taking advantage of structurally sparse rows.
  for (let r=0;r<h;r++) {
    const indices=[];
    for(let i=0;i<n;i++) if(D[r*n+i]!==0) indices.push(i);
    for(let a=0;a<indices.length;a++) {
      const i=indices[a], v=rho*D[r*n+i];
      for(let b=0;b<=a;b++) {const j=indices[b];H[i*n+j]+=v*D[r*n+j];}
    }
  }
  const triangular=cholesky(H,n);
  const base=Float32Array.from(triangular(Float64Array.from(q,v=>-v/objScale)));
  const B=new Float32Array(n*h);
  for(let r=0;r<h;r++) {
    const col=Float64Array.from(D.subarray(r*n,(r+1)*n),v=>rho*v);
    triangular(col);
    for(let i=0;i<n;i++) B[i*h+r]=col[i];
  }
  const state=new Float32Array(h*4);
  for (let r=0;r<h;r++) {
    const z0=rowProduct(D,r*n,x0);
    state[r*4]=Math.max(bounds[r*4],Math.min(bounds[r*4+1],z0));
  }
  return {n,h,D,B,base,bounds,state,scales,objScale,rho};
}
// Averaging late ADMM iterates can damp oscillations near nearly parallel
// active LP faces. Certify any averaged candidate independently, including
// the box-normal condition, since averages need not themselves be projections.
function diagnostics(model, prep, x, zu, checkNormal) {
  const {n,h,scales,objScale,rho,D,bounds}=prep;
  const dual=new Float64Array(h);
  let splitResidual=0,normalResidual=0;
  for(let j=0;j<h;j++) {
    dual[j]=objScale*rho*scales[j]*zu[4*j+1];
    const ax=rowProduct(D,j*n,x);
    splitResidual=Math.max(splitResidual,Math.abs(ax-zu[4*j])/scales[j]);
    if(checkNormal) {
      const projected=Math.max(bounds[4*j],Math.min(bounds[4*j+1],ax+zu[4*j+1]));
      normalResidual=Math.max(normalResidual,Math.abs(ax-projected)/scales[j]);
    }
  }
  return {...measure(model,x,dual.subarray(0,n),dual.subarray(n)),splitResidual,normalResidual};
}
function accurate(q,tol) {
  return Math.max(q.splitResidual,q.normalResidual,q.primalResidual)<=tol*(1+q.primalScale) &&
    q.dualResidual<=tol*(1+q.dualScale);
}
// The scalar and batched engines run the same stopping test for each problem.
// A lane retains its first certified solution while harder neighbors finish.
function* iterationsFor(model,options,graphics,preparation) {
  const history=[];
  const averageX=new Float64Array(preparation.n), averageZU=new Float64Array(4*preparation.h);
  let samples=0,iterations=0,x,quality,converged=false,averaged=false;
  {
    while(iterations<options.maxIterations) {
      // Batch the expensive driver synchronization. Convergence and the
      // objective are measured in the submitted model's original units.
      // Live control pays at most two readbacks at the default 64-step
      // cap. Offline solves retain the finer early stopping schedule.
      const block=options.realtime ? (iterations===0?32:64) : (iterations===0?1:iterations<12?4:24);
      const count=Math.min(block,options.maxIterations-iterations);
      const state=yield count;
      iterations+=count;
      x=Float64Array.from(state.x);
      quality=diagnostics(model,preparation,x,state.zu,false);
      if (![quality.objective,quality.primalResidual,quality.dualResidual,quality.splitResidual].every(Number.isFinite)) {
        throw Error('ADMM produced a nonfinite iterate. Check the problem scaling.');
      }
      converged=accurate(quality,options.tolerance);
      if(!converged && iterations>=250) {
        if(samples===24){samples=0;averageX.fill(0);averageZU.fill(0);}
        samples++;
        for(let i=0;i<x.length;i++) averageX[i]+=(x[i]-averageX[i])/samples;
        for(let i=0;i<state.zu.length;i++) averageZU[i]+=(state.zu[i]-averageZU[i])/samples;
        if(samples>=3) {
          const candidate=diagnostics(model,preparation,averageX,averageZU,true);
          if(accurate(candidate,options.tolerance)){
            quality=candidate;x=averageX.slice();converged=true;averaged=true;
          }
        }
      }
      const item={iteration:iterations,objective:quality.objective,primalResidual:quality.primalResidual,
        dualResidual:quality.dualResidual,splitResidual:quality.splitResidual,averaged};
      history.push(item);options.progress?.(item);
      if(converged) break;
    }
    return {...quality,x,iterations,history,converged,status:converged?(averaged?'Converged (averaged iterate)':'Converged'):'Iteration limit reached',
      backend:graphics.backend,adapter:graphics.adapter,software:graphics.software,rho:preparation.rho,averaged};
  }
}

function stack(prepared) {
  const {n,h}=prepared[0], lanes=prepared.length;
  if(lanes===1)return prepared[0];
  const merged={n,h,lanes};
  for(const k of ['D','B','base','bounds','state']) {
    const span=prepared[0][k].length;
    merged[k]=new Float32Array(lanes*span);
    prepared.forEach((p,i)=>merged[k].set(p[k],i*span));
  }
  return merged;
}
export async function admmMany(models,options,graphics) {
  if(!models.length)return [];
  const {n,m}=models[0], h=m+n;
  if(models.some(model=>model.n!==n||model.m!==m)) throw Error('Batch shape mismatch.');
  const prepared=models.map(model=>prepareADMM(model,options.rho));
  const jobs=models.map((model,i)=>iterationsFor(model,i?{...options,progress:null}:options,graphics,prepared[i]));
  const steps=jobs.map(job=>job.next());
  const driver=await graphics.allocate(stack(prepared));
  let readbacks=0;
  try {
    for (;;) {
      const active=steps.find(s=>!s.done);
      if(!active) return steps.map(s=>({...s.value,kernel:driver.kernel,execution:graphics.execution,readbacks}));
      const {x,zu}=await driver.step(active.value);readbacks++;
      for(let i=0;i<jobs.length;i++) if(!steps[i].done) {
        steps[i]=jobs[i].next({x:x.subarray(i*n,(i+1)*n),zu:zu.subarray(4*i*h,4*(i+1)*h)});
      }
    }
  } finally {driver.dispose();}
}
export async function admm(model,options,graphics) {
  return (await admmMany([model],options,graphics))[0];
}
