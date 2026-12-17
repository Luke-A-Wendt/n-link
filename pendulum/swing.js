// Receding-horizon swing-up. No reference trajectory, phase or balancing
// controller. The only target is the upright equilibrium on each circle.
const vec=n=>new Float64Array(n);
const mat=(m,n)=>Array.from({length:m},()=>vec(n));
const clip=(v,a,b)=>Math.max(a,Math.min(b,v));
const wrap=x=>x-2*Math.PI*Math.round(x/(2*Math.PI));
function dot(a,b){
 let sum=0;
 for(let i=0;i<a.length;i++)sum+=a[i]*b[i];
 return sum;
}
export function swingPlanner(c){
 const {size:s,d,links:n,dt:h,N}=c,du=c.slew*h;
 const R=.002/n,weights=[.5,...Array(n).fill(1),.05,...Array(n).fill(.04)];
 const limits=[c.rail-.25,...Array(n).fill(Infinity),.8*c.speed,...Array(n).fill(.9*c.spin)];
 // Separate proposal stream. The controller has no access to future
 // disturbances, even in repeatable experiments.
 let bits=(c.seed^0xca48b51c)>>>0;
 const draw=()=>((bits=(Math.imul(bits,1664525)+1013904223)>>>0)+.5)/4294967296;
 function stage(x,u,final=false,g,D){
   let value=R*u*u;
   for(let j=0;j<s;j++){
     const e=j>0&&j<d?wrap(x[j]-Math.PI/2):x[j];
     const b=e-clip(e,-limits[j],limits[j]);
     const w=weights[j]*(final?(j>=d?32:8):1),pen=(j===0?32:3.2)*(final?8:1);
     if(g){g[j]=w*e+pen*b;D[j]=w+(b?pen:0);}
     value+=w*e*e+pen*b*b;
   }
   return .5*value;
 }
 function rollout(model,x,prev,policy,ceiling=Infinity,screen=true){
   const states=[x],controls=vec(N);
   let cost=0;
   for(let i=0;i<N;i++){
     const u=policy(x,i);
     prev=controls[i]=clip(u,Math.max(-c.force,prev-du),Math.min(c.force,prev+du));
     cost+=stage(x,prev);
     // Every remaining term is nonnegative.
     if(cost>=ceiling)return {cost:Infinity};
     x=model.step(x,prev,h);
     // Stop integrating a divergent *hypothesis*. This never moves the plant.
     if(!x.every(Number.isFinite)||(screen&&Math.abs(x[0])>2*c.rail)||x.slice(d).some(v=>Math.abs(v)>200))return {cost:Infinity};
     states.push(x);
   }
   return {states,controls,cost:cost+stage(x,0,true)};
 }
 function policy(base,K,v=null,alpha=1,shift=0){
   return (x,i)=>{
     const j=i+shift;
     if(j===N)return 0;
     let u=base.controls[j]+(v?alpha*v[j]:0);
     for(let l=0;l<s;l++)u+=K[j][l]*(x[l]-base.states[j][l]);
     return u;
   };
 }
 // A sinusoid is only a search proposal in *cart position*. The force to
 // try depends on all the angles and velocities along its own simulation.
 function explore(model){
   const f=(1.4+3*draw())/Math.sqrt(n);
   const a=(.2+.8*draw())*Math.min(.8*c.rail,c.speed/f),phase=2*Math.PI*draw();
   return (y,i)=>{
     const arg=f*h*i+phase,p=a*Math.sin(arg),v=a*f*Math.cos(arg);
     const acc=-f*f*p+5*(p-y[0])+4*(v-y[d]);
     return (acc-model.cartAcceleration(y,0))/model.cartResponse(y)[0];
   };
 }
 // Backward pass for the regularized local quadratic model. Store its
 // scalar pivots as well as the gains for the constrained worker problem.
 const S=mat(s,s),T=mat(s,s),g=vec(s),pg=vec(s),D=vec(s),w=vec(s);
 function backward(model,z,damping){
   const K=mat(N,s),k=vec(N),pivot=vec(N),linear=vec(N),steps=Array(N);
   stage(z.states[N],0,true,pg,D);
   for(let i=0;i<s;i++){S[i].fill(0);S[i][i]=D[i];}
   for(let t=N-1;t>=0;t--){
     const x=z.states[t],u=z.controls[t];
     const {A,B}=steps[t]=model.linearize(x,u,h);
     stage(x,u,false,g,D);
     for(let i=0;i<s;i++){
       w[i]=dot(S[i],B);
       T[i].fill(0);
       for(let j=0;j<s;j++){
         const a=S[i][j];
         for(let l=0;l<s;l++)T[i][l]+=a*A[j][l];
       }
     }
     const eta=pivot[t]=R+dot(B,w)+damping,nu=linear[t]=R*u+dot(B,pg);
     if(!(eta>0&&Number.isFinite(eta+nu)))return null;
     k[t]=-nu/eta;
     for(let i=0;i<s;i++){
       let ki=0;
       for(let j=0;j<s;j++){ki+=w[j]*A[j][i];g[i]+=A[j][i]*pg[j];}
       K[t][i]=-ki/eta;
       g[i]+=K[t][i]*nu;
       for(let j=0;j<=i;j++){
         let a=i===j?D[i]:0;
         for(let l=0;l<s;l++)a+=A[l][i]*T[l][j];
         S[i][j]=S[j][i]=a+ki*K[t][j];
       }
     }
     pg.set(g);
   }
   return {K,k,pivot,linear,steps};
 }
 function improve(model,z,prev,pass,v){
   for(let alpha=1;alpha>=1/64;alpha*=.5){
     const trial=rollout(model,z.states[0],prev,policy(z,pass.K,v,alpha),z.cost, !z.extended);
     if(trial.cost<z.cost)return {...trial,K:pass.K,alpha,extended:z.extended};
   }
   return z;
 }
 function plan(model,x,prev,prior){
   let z=rollout(model,x,prev,prior?policy(prior,prior.K,null,1,1):()=>0);
   const trials=prior&&isFinite(z.cost)?1:8;
   for(let i=0;i<trials;i++){
     const seed=rollout(model,x,prev,explore(model),z.cost);
     if(seed.cost<z.cost)z=seed;
   }
   if(!Number.isFinite(z.cost)){
     // With high outward velocity the physical rail stop can be
     // unavoidable. Lift the cheap cart screening threshold and keep
     // the free-flight penalties, force limits and optimization active.
     z=rollout(model,x,prev,()=>0,Infinity,false);
     z.extended=true;
     if(!Number.isFinite(z.cost))throw Error('No finite prediction at this speed.');
   }
   const seedCost=z.cost;
   let damp=.0002,pass;
   for(let j=0;j<(prior?2:4);j++){
     pass=backward(model,z,damp);
     if(!pass)break;
     const next=improve(model,z,prev,pass,pass.k);
     damp*=z===next?5:.7;
     z=next;
   }
   z.K=pass?.K??mat(N,s);
   z.seedCost=seedCost;
   return z;
 }
 // The first command is already in flight. Use v_0 = 0, then independent
 // innovations v_1 ... v_m and v_i = 0 thereafter. Completing squares
 // gives the exact diagonal objective in these feedback coordinates.
 function prepare(model,z,m,prev){
   const pass=backward(model,z,.0002);
   if(!pass)throw Error('Unstable local linearization');
   const {pivot,linear,steps,K}=pass;
   const P=vec(m*m),q=vec(m),A=[],l=[],u=[];
   const scale=Math.max(...pivot.subarray(1,m+1));
   let X=mat(s,m),Y=mat(s,m),last=vec(m);
   function bound(row,base,limit){
     A.push(row);l.push(Math.min(0,-limit-base));u.push(Math.max(0,limit-base));
   }
   for(let i=0;i<m;i++){
     const t=i+1,{A:F,B}=steps[t],U=vec(m),V=vec(m);
     P[i*(m+1)]=pivot[t]/scale;q[i]=linear[t]/scale;
     for(let j=0;j<=i;j++){
       U[j]=j===i?1:0;
       for(let a=0;a<s;a++)U[j]+=K[t][a]*X[a][j];
       V[j]=U[j]-last[j];
       for(let a=0;a<s;a++){
         let y=B[a]*U[j];
         for(let b=0;b<s;b++)y+=F[a][b]*X[b][j];
         Y[a][j]=y;
       }
     }
     bound(U,z.controls[t],c.force);
     bound(V,z.controls[t]-z.controls[t-1],du);
     bound(Y[0].slice(),z.states[t+1][0],c.rail);
     [X,Y]=[Y,X];last=U;
   }
   const qp={P,q,A,l,u,lb:vec(m).fill(-c.trust),ub:vec(m).fill(c.trust)};
   function refine(direction){
     if(direction?.length!==m||!direction.every(Number.isFinite))return z;
     const v=vec(N);
     for(let i=0;i<m;i++)v[i+1]=clip(direction[i],-c.trust,c.trust);
     return improve(model,z,prev,pass,v);
   }
   return {qp,refine};
 }
 return {plan,prepare};
}
