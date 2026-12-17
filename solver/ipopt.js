// Upstream browser CommonJS wrappers are isolated inside the numerical worker.
const base = new URL('./ipopt-runtime/', import.meta.url);
let initialized;
export function getIpopt() {
  if (!initialized) initialized = initialize();
  return initialized;
}
async function initialize() {
  self.module = {exports:{}};
  self.exports = self.module.exports;
  await import('./ipopt-runtime/casadi_wasm.js');
  const create = self.module.exports;
  self.module = {exports:{}};
  self.exports = self.module.exports;
  self.__dirname = base.href;
  self.require = id => {
    if (id === './casadi_wasm.js') return create;
    if (id === 'path') return {join:(url,file)=>new URL(file === 'libcasadi_nlpsol_ipopt.so' ? 'ipopt.wasm' : file,url).href};
    throw Error('Unexpected runtime import ' + id);
  };
  await import('./ipopt-runtime/casadi.js');
  const ca = await self.module.exports();
  await ca.load_nlpsol('ipopt');
  return ca;
}
export async function ipopt(model, {tolerance, maxIterations}, initializeRuntime=getIpopt) {
  const {n,m,P,q,A,l,u,lb,ub,x0,constant} = model;
  const ca = await initializeRuntime(), owned=[];
  const keep = v => {owned.push(v);return v;};
  const dm = v => keep(ca.DM(Array.from(v)));
  const mx = v => keep(ca.MX(v));
  const sparseMatrix = (v,rows,cols) => {
    // CasADi's reshape reads column major. Zeros stay structural zeros in
    // the graph and the Ipopt sparse Hessian/Jacobian passed to MUMPS.
    const colMajor = new Float64Array(rows*cols);
    for (let i=0;i<rows;i++) for (let j=0;j<cols;j++) colMajor[j*rows+i]=v[i*cols+j];
    const reshaped=keep(ca.reshape(dm(colMajor),rows,cols));
    return mx(keep(ca.sparsify(reshaped)));
  };
  try {
    const x=keep(ca.MX.sym('x',n));
    let cost=keep(ca.dot(mx(dm(q)),x));
    if (P.some(v=>v!==0)) {
      const px=keep(ca.mtimes(sparseMatrix(P,n,n),x));
      const quad=keep(ca.times(mx(0.5),keep(ca.dot(x,px))));
      cost=keep(ca.plus(cost,quad));
    }
    if (constant) cost=keep(ca.plus(cost,mx(constant)));
    const dict={x,f:cost};
    if (m) dict.g=keep(ca.mtimes(sparseMatrix(A,m,n),x));
    const solver=keep(ca.nlpsol('wiki_qp','ipopt',dict,{
      print_time:false,error_on_fail:false,
      ipopt:{print_level:0,sb:'yes',tol:tolerance,max_iter:maxIterations,acceptable_iter:0,
        bound_relax_factor:0,fixed_variable_treatment:'make_constraint',mu_strategy:'adaptive',
        // Some finite transport models contain an implied final marginal equality.
        dependency_detector:'mumps',dependency_detection_with_rhs:'yes'}
    }));
    const args={x0:dm(x0),lbx:dm(lb),ubx:dm(ub)};
    if (m) {args.lbg=dm(l);args.ubg=dm(u);}
    const sol=solver.call(args);Object.values(sol).forEach(keep);
    const stats=solver.stats(), traces=stats.iterations||{}, history=[];
    for (const v of Object.values(traces)) if (v?.delete) keep(v);
    if (traces.obj) for (let i=0;i<Number(traces.obj.size());i++) history.push({
      iteration:i,objective:traces.obj.at(i),primalResidual:traces.inf_pr.at(i),dualResidual:traces.inf_du.at(i),barrier:traces.mu.at(i)
    });
    return {x:Float64Array.from(sol.x.nonzeros()),lamBound:Float64Array.from(sol.lam_x.nonzeros()),
      lamRow:Float64Array.from(sol.lam_g.nonzeros()),backend:'Ipopt WASM',iterations:Number(stats.iter_count),
      converged:Boolean(stats.success),status:stats.return_status,history};
  } finally {
    for (let i=owned.length-1;i>=0;i--) owned[i].delete();
  }
}
