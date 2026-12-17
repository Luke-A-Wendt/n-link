// Planar cart and serial link chain, with the geometry and inertias of model_2.py.
// Absolute angles start on the positive horizontal axis. Upright is +π/2.
// State order is [x, θ₁, …, θₙ, ẋ, ω₁, …, ωₙ]. A force is held for one interval.
// Nodes are indexed from the cart (0) outwards. Keep the named endpoints
// for recorded taps and allow an integer for any link's distal joint.
export function impulseNode(target,links){
  if(target==='cart')return 0;
  if(target==='tip')return links;
  return Number.isInteger(target)&&target>=1&&target<=links?target:-1;
}

export function makePlant(links, {massScale=1, lengthScale=1, drag=0}={}) {
  if (!Number.isInteger(links) || links<1 || links>7) throw RangeError('Choose one to seven links.');
  if (![massScale,lengthScale,drag].every(Number.isFinite) || massScale<=0 || lengthScale<=0 || drag<0) {
    throw RangeError('Use positive mass and length scales and nonnegative cart drag.');
  }
  const d=links+1, size=2*d, gravity=9.81;
  const length=lengthScale, inertia=massScale*length*length;
  const arm=Float64Array.from({length:d}, (_,i)=>(d-i)*massScale*length);
  // These arrays stay private to this synchronous integrator. Returned states and
  // Jacobians own their storage, including when the same plant is used repeatedly.
  const lower=new Float64Array(d*d), sin=new Float64Array(d), cos=new Float64Array(d);
  const acceleration=new Float64Array(d), rhs=new Float64Array(d*size);

  function factorAndSolve(z,force) {
    // The mass at each tip receives motion from every preceding link. Eliminating
    // the Cartesian positions gives Mᵢⱼ = m(d−max(i,j))l² cos(θᵢ−θⱼ) + Iδᵢⱼ.
    lower[0]=1+links*massScale;
    acceleration[0]=force-drag*z[d];
    for (let i=1;i<d;i++) {
      const s=Math.sin(z[i]), c=Math.cos(z[i]), w=z[d+i];
      // Preserve exact vertical equilibria despite the floating representation of π/2.
      sin[i]=Math.abs(s)<Number.EPSILON ? 0 : s;
      cos[i]=Math.abs(c)<Number.EPSILON ? 0 : c;
      lower[i*d]=-arm[i]*sin[i];
      lower[i*d+i]=arm[i]*length+inertia;
      acceleration[0]+=arm[i]*cos[i]*w*w;
      acceleration[i]=-gravity*arm[i]*cos[i];
      for (let j=1;j<i;j++) {
        const common=arm[i]*length;
        lower[i*d+j]=common*(cos[i]*cos[j]+sin[i]*sin[j]);
        const sine=common*(sin[i]*cos[j]-cos[i]*sin[j]);
        acceleration[i]-=sine*z[d+j]*z[d+j];
        acceleration[j]+=sine*w*w;
      }
    }

    // Cholesky factorization of the positive definite inertia matrix.
    for (let i=0;i<d;i++) {
      for (let j=0;j<=i;j++) {
        let a=lower[i*d+j];
        for (let k=0;k<j;k++) a-=lower[i*d+k]*lower[j*d+k];
        lower[i*d+j]=i===j ? Math.sqrt(a) : a/lower[j*d+j];
      }
    }
    solveColumns(acceleration,1,0);
  }

  function solveColumns(buffer,columns,offset) {
    for (let i=0;i<d;i++) {
      const row=offset+i*columns;
      for (let j=0;j<i;j++) {
        const other=offset+j*columns, weight=lower[i*d+j];
        for (let c=0;c<columns;c++) buffer[row+c]-=weight*buffer[other+c];
      }
      for (let c=0;c<columns;c++) buffer[row+c]/=lower[i*d+i];
    }
    for (let i=d-1;i>=0;i--) {
      const row=offset+i*columns;
      for (let j=i+1;j<d;j++) {
        const other=offset+j*columns, weight=lower[j*d+i];
        for (let c=0;c<columns;c++) buffer[row+c]-=weight*buffer[other+c];
      }
      for (let c=0;c<columns;c++) buffer[row+c]/=lower[i*d+i];
    }
  }

  function checkState(x){
    if(x?.length!==size||!x.every(Number.isFinite))
      throw RangeError('The state must contain the finite positions and rates of the selected chain.');
  }

  // M(q) Δν = J(q)ᵀ j. An impulse changes only generalized velocities.
  // The same inertia factor used for a force step is reused for the impulse.
  function impulse(state,{target,jx,jy=0}={}){
    checkState(state);
    const node=impulseNode(target,links);
    if(node<0||!Number.isFinite(jx)||!Number.isFinite(jy))
      throw RangeError('An impulse needs the cart or a link node and a finite vector in N·s.');
    factorAndSolve(state,0);
    const dv=new Float64Array(d),next=Array.from(state);
    dv[0]=jx;
    // Only columns through the selected node contribute to Jᵀj.
    // The coupled inertia solve still updates *all* generalized rates.
    for(let i=1;i<=node;i++)dv[i]=length*(cos[i]*jy-sin[i]*jx);
    solveColumns(dv,1,0);
    for(let i=0;i<d;i++)next[d+i]+=dv[i];
    return next;
  }
  const response=new Float64Array(d);
  function cartColumn(){
    response.fill(0);response[0]=1;
    solveColumns(response,1,0);
  }
  function cartResponse(state){
    checkState(state);
    factorAndSolve(state,0);cartColumn();
    return Array.from(response);
  }
  function cartAcceleration(state,force){
    checkState(state);
    if(!Number.isFinite(force))throw RangeError('Use a finite force in newtons.');
    factorAndSolve(state,force);
    return acceleration[0];
  }

  const columns=size+1;
  function derivative(z,force,out,tangent,held) {
    factorAndSolve(z,force);
    if(held){
      // Solve for the reaction keeping the cart fixed at the stop. Links
      // continue to evolve, including their coupling to that reaction.
      cartColumn();
      const reaction=-acceleration[0]/response[0];
      acceleration[0]=0;
      for(let i=1;i<d;i++)acceleration[i]+=reaction*response[i];
    }
    for (let i=0;i<d;i++) {
      out[i]=z[d+i];
      out[d+i]=acceleration[i];
    }
    if (!tangent) return;
    // Differentiate M a = b via M da = db − (dM) a. Each column carries the
    // derivative with respect to one initial state component or the held force.
    rhs.fill(0);
    rhs[d]=-drag;
    for (let i=1;i<d;i++) {
      const row=i*size, w=z[d+i];
      rhs[i]=arm[i]*(cos[i]*acceleration[i]-sin[i]*w*w);
      rhs[d+i]=2*arm[i]*cos[i]*w;
      rhs[row+i]=arm[i]*(gravity*sin[i]+cos[i]*acceleration[0]);
      for (let j=1;j<d;j++) {
        if (j===i) continue;
        const common=arm[Math.max(i,j)]*length;
        const sine=common*(sin[i]*cos[j]-cos[i]*sin[j]);
        const cosine=common*(cos[i]*cos[j]+sin[i]*sin[j]);
        const angleTerm=sine*acceleration[j]-cosine*z[d+j]*z[d+j];
        rhs[row+i]+=angleTerm;
        rhs[row+j]-=angleTerm;
        rhs[row+d+j]=-2*sine*z[d+j];
      }
    }
    const offset=size+d*columns;
    for(let j=0;j<d*columns;j++) out[size+j]=z[offset+j];
    out.fill(0,offset);
    out[offset+size]=1;
    for (let i=0;i<d;i++) {
      for(let j=1;j<size;j++) {
        const coefficient=rhs[i*size+j];
        if (coefficient===0) continue;
        for(let c=0;c<columns;c++) out[offset+i*columns+c]+=coefficient*z[size+j*columns+c];
      }
    }
    solveColumns(out,columns,offset);
  }

  // The same RK4 stages advance the physical and variational equations. The
  // substep count is independent of the trajectory, so A and B differentiate
  // the discrete step actually used for simulation and feasibility checks.
  const work=Array.from({length:6},()=>new Float64Array(size*(1+columns)));
  const maxStep=Math.min(0.02*Math.sqrt(Math.min(1,length/.9)),0.75/Math.max(1,drag));
  function integrate(state,force,dt,tangent,visit,held=false) {
    if (state.length!==size || !state.every(Number.isFinite) || !Number.isFinite(force) || !Number.isFinite(dt) || dt<0) {
      throw RangeError('Check the state, force and time step for the selected chain.');
    }
    const [z,temp,k1,k2,k3,k4]=work;
    const count=tangent ? z.length : size;
    z.set(state);
    if (tangent) {
      z.fill(0,size);
      for (let i=0;i<size;i++) z[size+i*columns+i]=1;
    }
    const steps=Math.max(1,Math.ceil(dt/maxStep)), h=dt/steps;
    for (let j=0;j<steps;j++) {
      derivative(z,force,k1,tangent,held);
      for(let i=0;i<count;i++) temp[i]=z[i]+0.5*h*k1[i];
      derivative(temp,force,k2,tangent,held);
      for(let i=0;i<count;i++) temp[i]=z[i]+0.5*h*k2[i];
      derivative(temp,force,k3,tangent,held);
      for(let i=0;i<count;i++) temp[i]=z[i]+h*k3[i];
      derivative(temp,force,k4,tangent,held);
      for(let i=0;i<count;i++) z[i]+=h*(k1[i]+2*k2[i]+2*k3[i]+k4[i])/6;
      if(visit)visit(z.subarray(0,size),j+1,steps);
    }
    const next=Array.from(z.subarray(0,size));
    if (!tangent) return next;
    const A=[], B=[];
    for (let i=0;i<size;i++) {
      const row=size+i*columns;
      A.push(Array.from(z.subarray(row,row+size)));
      B.push(z[row+size]);
    }
    return {A,B,next};
  }
  return {
    impulse,cartResponse,cartAcceleration,maxStep,
    heldStep:(state,dt)=>{
      if(state[d]!==0)throw RangeError('Resolve the impact before integrating at a stop.');
      return integrate(state,0,dt,false,null,true);
    },
    step:(state,force,dt,visit)=>integrate(state,force,dt,false,visit),
    linearize:(state,force,dt)=>integrate(state,force,dt,true)
  };
}
