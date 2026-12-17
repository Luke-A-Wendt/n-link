/** Common dense convex QP format. Flat matrices use row-major order. */
function vector(value, length, label, fill, test = Number.isFinite) {
  if (value == null) return new Float64Array(length).fill(fill);
  if (value.length !== length) throw Error(label + ' has an incorrect length.');
  const out = Float64Array.from(value);
  for (const x of out) if (!test(x)) throw Error(label + ' contains an invalid number.');
  return out;
}
function matrix(value, rows, cols, name) {
  if (value == null) return new Float64Array(rows * cols);
  if ((Array.isArray(value[0]) || ArrayBuffer.isView(value[0]))) {
    if (value.length !== rows) throw Error(name + ' has an incorrect row count.');
    const out = new Float64Array(rows * cols);
    for (let i = 0; i < rows; i++) out.set(vector(value[i], cols, name + ' row', 0), i * cols);
    return out;
  }
  return vector(value, rows * cols, name, 0);
}
export function normalize(raw) {
  const n = raw.q?.length;
  if (!Number.isSafeInteger(n) || n < 1) throw Error('Provide a nonempty linear cost vector q.');
  const A = raw.A ?? [];
  const m = Array.isArray(A[0]) || ArrayBuffer.isView(A[0]) ? A.length : A.length / n;
  if (!Number.isSafeInteger(m)) throw Error('Constraint matrix A has the wrong size.');
  const P = matrix(raw.P, n, n, 'P');
  for (let i = 1; i < n; i++) for (let j = 0; j < i; j++) {
    const a = P[n*i+j], b = P[n*j+i];
    if (Math.abs(a-b) > 1e-10*(1+Math.max(Math.abs(a),Math.abs(b)))) throw Error('P must be symmetric.');
    P[n*i+j] = P[n*j+i] = (a+b)/2;
  }
  const lower = x => Number.isFinite(x) || x === -Infinity;
  const upper = x => Number.isFinite(x) || x === Infinity;
  const lb = vector(raw.lb, n, 'lb', -Infinity, lower);
  const ub = vector(raw.ub, n, 'ub', Infinity, upper);
  const l = vector(raw.l, m, 'l', -Infinity, lower);
  const u = vector(raw.u, m, 'u', Infinity, upper);
  for (const [lo, hi] of [[lb,ub],[l,u]]) for (let i=0;i<lo.length;i++) {
    if (lo[i] > hi[i]) throw Error('Lower bound exceeds upper bound at row ' + (i+1) + '.');
  }
  const constant = raw.constant ?? 0;
  if (!Number.isFinite(constant)) throw Error('The objective constant must be finite.');
  const x0 = vector(raw.x0, n, 'x0', 0);
  if (!raw.x0) for (let i=0;i<n;i++) x0[i] = Math.max(lb[i],Math.min(ub[i],0));
  return {n,m,P,q:vector(raw.q,n,'q',0),A:matrix(A,m,n,'A'),l,u,lb,ub,x0,constant};
}
export function rowProduct(A, offset, x) {
  let sum = 0;
  for (let i = 0; i < x.length; i++) sum += A[offset+i]*x[i];
  return sum;
}
export function measure(model, x, lamBound, lamRow) {
  const {P,q,A,l,u,lb,ub,n,m,constant} = model;
  let objective = constant, primalResidual = 0, dualResidual = 0;
  let primalScale = 1, dualScale = 1;
  const grad = new Float64Array(n);
  for (let i=0;i<n;i++) {
    const px = rowProduct(P,i*n,x);
    objective += (0.5*px+q[i])*x[i];
    primalResidual = Math.max(primalResidual,lb[i]-x[i],x[i]-ub[i]);
    primalScale = Math.max(primalScale,Math.abs(x[i]));
    grad[i] = px + q[i] + lamBound[i];
    dualScale = Math.max(dualScale,Math.abs(px),Math.abs(q[i]),Math.abs(lamBound[i]));
  }
  for (let j=0;j<m;j++) {
    const ax = rowProduct(A,j*n,x);
    primalResidual = Math.max(primalResidual,l[j]-ax,ax-u[j]);
    primalScale = Math.max(primalScale,Math.abs(ax));
    for (let i=0;i<n;i++) grad[i] += A[j*n+i]*lamRow[j];
  }
  for (const val of grad) dualResidual = Math.max(dualResidual,Math.abs(val));
  return {objective,primalResidual,dualResidual,primalScale,dualScale};
}
