A cart at its force limit can still have a large tracking error. How should the controller value a little more force against a change elsewhere in the swing? Ipopt solves for a correction and a set of multipliers together. The multipliers quantify which limits are binding in the local model and how valuable it would be to relax them.

## Where Ipopt enters the controller

The browser performs sequential quadratic programming (SQP). A nonlinear simulation supplies a candidate trajectory. Linearized dynamics and a quadratic cost model produce a convex subproblem in $p$ free corrections $v$. Each correction enters at one interval and can change every subsequent force through the feedback coordinates.

$$
\begin{aligned}
\text{minimize}\quad & f(v)=\tfrac12 v^T P v+q^T v\\
\text{subject to}\quad & l\le Av\le u,\\
& -\Delta\mathbf 1\le v\le \Delta\mathbf 1 .
\end{aligned}
$$

Here $p$ counts intervals, $v$ collects the free corrections, $q$ is the linear cost vector, and $u$ is the upper bound on the affine rows. The physical force at time $k$ is $u_k$. The trust radius $\Delta$ limits the size of the free correction. The current trajectory corresponds to $v=0$. For a weighted residual vector $r$ and its derivative $J$ with respect to $v$, a first-order residual model gives

$$
\tfrac12\|r+Jv\|_2^2-\tfrac12\|r\|_2^2
=\tfrac12 v^T J^TJv+(J^Tr)^Tv.
$$

The worker receives $P=J^TJ/\sigma$ and $q=J^Tr/\sigma$, where $\sigma$ is the largest diagonal entry of $J^TJ$. The current cost drops out, so $f(v)<0$ predicts an improvement.

Ipopt can solve general nonlinear programs. In this lab the browser sends it the **inner QP**. Choosing [ADMM](admm.html) replaces the inner solver and leaves the outer formulation in place. This distinction matters when interpreting convergence. Solving the QP accurately determines a direction for the nonlinear problem.

## From bounds to optimality conditions

To analyze a two-sided row $l_i\le A_{i,:}v\le u_i$, write $A_{i,:}v\le u_i$ and $-A_{i,:}v\le-l_i$, omitting infinite sides. Treat matching finite bounds as one equality. Include any finite variable bounds in the same way. Denote the resulting inequalities by $Gv\le b$ and the equalities by $Ev=e$. This is an equivalent mathematical representation. The actual browser interface keeps the original lower and upper bounds.

For $m$ inequalities, introduce a slack $s=b-Gv\in\mathbb R^m_+$, a nonnegative multiplier $y$, and an unrestricted equality multiplier $\nu$. The Lagrangian before introducing slacks is

$$
L(v,\nu,y)=f(v)+\nu^T(Ev-e)+y^T(Gv-b).
$$

The Karush–Kuhn–Tucker (KKT) equations are

$$
\begin{aligned}
Pv+q+E^T\nu+G^Ty&=0,\\
Ev-e&=0,\\
Gv+s-b&=0,\\
s_i y_i&=0,\qquad s_i,y_i\ge 0 .
\end{aligned}
$$

A positive slack forces a zero multiplier. An active inequality may carry a positive multiplier. Where the optimal value is differentiable in $b_i$, its derivative is $-y_i^\star$. The price is measured in the submitted QP's objective units. Scaling the objective by a positive constant scales these prices by the same constant.

For $P\succeq 0$, feasible primal and dual variables satisfying these equations certify a global optimum of the QP. Indeed, for any other feasible $\tilde v$, stationarity and complementarity give

$$
\begin{aligned}
f(\tilde v)-f(v^\star)
&=\tfrac12\|\tilde v-v^\star\|_P^2
 +(y^\star)^T(b-G\tilde v)\\
&\ge 0,
\end{aligned}
$$

where $\|d\|_P^2=d^T P d$. This argument applies to the convex local approximation. The full swing-up includes nonlinear dynamics and can have many local optima.

## A barrier for the active limits

At a boundary, $s_i y_i=0$ asks the algorithm to choose which variable can be positive. An interior-point method follows a smooth approximation with $s_i>0$ and $y_i>0$. The logarithmic barrier problem for $\mu>0$ is

$$
\begin{aligned}
\text{minimize}\quad & \phi_\mu(v,s)=f(v)-\mu\sum_{i=1}^m\log s_i\\
\text{subject to}\quad & Ev=e,\quad Gv+s=b .
\end{aligned}
$$

Stationarity with respect to $s_i$ gives $y_i=\mu/s_i$. Thus the last KKT equation becomes $s_i y_i=\mu$. Exactly on this central path the sum $s^Ty=m\mu$ measures aggregate complementarity. As $\mu$ decreases, an inactive inequality can retain positive slack while its multiplier approaches zero. A constraint with a positive limiting multiplier instead loses slack.

Ipopt uses an adaptive barrier parameter. It can move toward feasibility, stationarity and complementarity simultaneously. Its internal iterates need not sit on this ideal path.

## One active limit

Use the same one-dimensional correction as in the [ADMM example](admm.html#a-force-limit-in-one-dimension).

$$
\begin{aligned}
\text{minimize}\quad & v^2-2v\\
\text{subject to}\quad & -2\le v\le 2,\qquad 2v\le 1 .
\end{aligned}
$$

The unconstrained minimizer is $1$, so the force limit binds at $v^\star=1/2$. Both trust bounds have positive slack. The active multiplier satisfies $2v^\star-2+2y^\star=0$, hence $y^\star=1/2$. Increasing the right side of $2v\le 1$ by a small $\delta>0$ reduces the optimal cost by $\delta/2-\delta^2/4$.

The slacks are $2-v$, $2+v$ and $1-2v$. The exact barrier minimizer solves the scalar equation

$$
2v-2+\mu\left(
\frac{1}{2-v}-\frac{1}{2+v}+\frac{2}{1-2v}
\right)=0.
$$

<figure style="margin:1.4rem 0"><div style="border:1px solid #333;border-radius:15px;background:#0b0b0b;overflow-x:auto"><svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 616 279" style="display:block;width:100%;min-width:445px;font-family:system-ui,sans-serif" role="img" aria-label="The constrained minimizer on the central path approaches 0.5 from below as the logarithmic barrier weight decreases."><text x="22" y="29" font-size="15" fill="#ededed" text-anchor="start" font-weight="650">Barrier minimizer</text><text x="574" y="29" font-size="15" fill="#bbb" text-anchor="end" font-weight="650">Limit 0.5</text><path d="M62 207H570" stroke="#333"/><text x="51" y="212" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0</text><path d="M62 172H570" stroke="#333"/><text x="51" y="177" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0.125</text><path d="M62 137H570" stroke="#333"/><text x="51" y="142" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0.25</text><path d="M62 102H570" stroke="#333"/><text x="51" y="107" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0.375</text><path d="M62 67H570" stroke="#bbb" stroke-width="2" stroke-dasharray="6 5"/><text x="51" y="72" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0.5</text><text x="62" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">1</text><text x="231.33" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">0.1</text><text x="400.67" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">0.01</text><text x="570" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">0.001</text><text x="316" y="262" font-size="15" fill="#ededed" text-anchor="middle" font-weight="550">Barrier weight μ  (log scale)</text><polyline points="62,207 67.13,201.07 72.26,195.29 77.39,189.69 82.53,184.24 87.66,178.96 92.79,173.85 97.92,168.9 103.05,164.13 108.18,159.51 113.31,155.06 118.44,150.78 123.58,146.65 128.71,142.68 133.84,138.87 138.97,135.21 144.1,131.69 149.23,128.33 154.36,125.1 159.49,122.02 164.63,119.07 169.76,116.25 174.89,113.56 180.02,110.99 185.15,108.55 190.28,106.22 195.41,104 200.55,101.89 205.68,99.89 210.81,97.99 215.94,96.18 221.07,94.47 226.2,92.84 231.33,91.31 236.46,89.85 241.6,88.47 246.73,87.17 251.86,85.94 256.99,84.78 262.12,83.69 267.25,82.65 272.38,81.68 277.52,80.76 282.65,79.9 287.78,79.09 292.91,78.32 298.04,77.6 303.17,76.93 308.3,76.29 313.43,75.7 318.57,75.14 323.7,74.61 328.83,74.12 333.96,73.66 339.09,73.23 344.22,72.82 349.35,72.44 354.48,72.09 359.62,71.75 364.75,71.44 369.88,71.15 375.01,70.88 380.14,70.62 385.27,70.38 390.4,70.16 395.54,69.95 400.67,69.75 405.8,69.57 410.93,69.4 416.06,69.24 421.19,69.09 426.32,68.95 431.45,68.82 436.59,68.7 441.72,68.59 446.85,68.48 451.98,68.38 457.11,68.29 462.24,68.2 467.37,68.12 472.51,68.05 477.64,67.98 482.77,67.91 487.9,67.85 493.03,67.79 498.16,67.74 503.29,67.69 508.42,67.64 513.56,67.6 518.69,67.56 523.82,67.52 528.95,67.49 534.08,67.46 539.21,67.42 544.34,67.4 549.47,67.37 554.61,67.34 559.74,67.32 564.87,67.3 570,67.28" fill="none" stroke="#fff" stroke-width="3" stroke-linejoin="round"/><circle cx="62" cy="207" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="231.33" cy="91.31" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="400.67" cy="69.75" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="570" cy="67.28" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/></svg></div><figcaption style="font-size:.92rem;line-height:1.5;color:#bbb;margin-top:.55rem">Central path for the scalar model. The white curve uses the minimizer of each barrier problem. An actual Ipopt run may take different intermediate steps.</figcaption></figure>

At $\mu=0.1$ the correction is approximately $0.413196$ and the force multiplier is $0.576013$. At $\mu=0.001$ they are $0.499002$ and $0.500865$. The multiplier remains finite even as the slack approaches zero.

## The primal–dual Newton step

Let $S=\operatorname{diag}(s)$, $Y=\operatorname{diag}(y)$. At a current iterate define the stationarity, equality, inequality and perturbed complementarity residuals

$$
\begin{aligned}
r_{\mathrm d}&=Pv+q+E^T\nu+G^Ty,\\
r_{\mathrm e}&=Ev-e,\\
r_{\mathrm p}&=Gv+s-b,\\
r_{\mathrm c}&=Sy-\mu\mathbf 1 .
\end{aligned}
$$

Differentiating the product $s_i y_i$ yields $y_i\,\delta s_i+s_i\,\delta y_i$. A Newton direction for these residuals therefore solves

$$
\begin{bmatrix}
P&E^T&G^T&0\\
E&0&0&0\\
G&0&0&I\\
0&0&S&Y
\end{bmatrix}
\begin{bmatrix}
\delta v\\ \delta\nu\\ \delta y\\ \delta s
\end{bmatrix}
=-
\begin{bmatrix}
r_{\mathrm d}\\ r_{\mathrm e}\\ r_{\mathrm p}\\ r_{\mathrm c}
\end{bmatrix}.
$$

Eliminating $\delta s$ and $\delta y$ gives an equivalent symmetric system. With $W=S^{-1}Y$ define

$$
K=P+G^T W G,\qquad
g=-r_{\mathrm d}+G^T S^{-1}(r_{\mathrm c}-Y r_{\mathrm p}).
$$

Then solve

$$
\begin{bmatrix}K&E^T\\E&0\end{bmatrix}
\begin{bmatrix}\delta v\\ \delta\nu\end{bmatrix}
=
\begin{bmatrix}g\\-r_{\mathrm e}\end{bmatrix}.
$$

Recover $\delta s=-r_{\mathrm p}-G\delta v$ and $\delta y=-S^{-1}(r_{\mathrm c}+Y\delta s)$. A nearly active limit can make $W_{ii}=y_i/s_i$ large. Its contribution to the curvature then resists motion across that boundary.

These equations expose the algebra before regularization. Ipopt uses an internal slack and bound representation and can regularize its augmented systems. The bundled build uses MUMPS for sparse linear algebra. Eliminating the chain's states before the QP can make $P$ dense, so a sparse solver still faces substantial work on a long horizon.

## Two separate line searches

**Within Ipopt**, the step must preserve positive slack and multiplier values. For a fraction-to-the-boundary parameter $0<\tau<1$ a representative primal cap is

$$
\alpha_{\mathrm p}^{\max}
=\min\left\{1,\min_{\delta s_i<0}\frac{-\tau s_i}{\delta s_i}\right\}.
$$

Use a cap of one if no component decreases. The dual bound uses $y_i,\delta y_i$ analogously. Ipopt's filter tracks both constraint violation and barrier objective. A trial may improve feasibility substantially while increasing the objective. Additional safeguards include a restoration phase when progress is difficult.

**Within SQP**, the controller takes the returned direction back to the nonlinear plant. The trial force contains the nominal input, a scaled correction and feedback for departures from the current trajectory. Force and slew limits act on the actual proposed commands. For a current trajectory $(x_k,u_k)$ and feedback gains $K_k$, a trial has the form

$$
\begin{aligned}
\tilde u_k&=\Pi_{\mathcal U_k}\left(u_k+\alpha v_k+K_k(\tilde x_k-x_k)\right),\\
\tilde x_{k+1}&=F_h(\tilde x_k,\tilde u_k).
\end{aligned}
$$

The interval $\mathcal U_k$ enforces amplitude and slew limits relative to the last applied or trial force. In the finite planner, starting at $\alpha=\min\{1,\Delta/\|v\|_\infty\}$ for a nonzero direction, the controller tries up to ten halvings. The trial must meet the nonlinear rollout checks, including the terminal envelope for the initial swing, and lower the nonlinear cost $\mathcal J$ by more than $10^{-10}(1+\mathcal J)$. If no step qualifies, the previous feasible plan remains in place.

The [continuous nonlinear controller](live.html#refining-future-commands) instead clips the correction componentwise, pins the current force and tries up to six halvings for a strict improvement of its rolling objective.

This second search checks the actual nonlinear objective for one fixed problem. After the next measurement, the horizon shifts and the objective changes. Comparing consecutive window costs does not test descent of a single function.

## Reading the stopping tests

The browser sends the requested tolerance to Ipopt's **tol** option and the iteration cap to **max_iter**. Ipopt tests the scaled overall nonlinear programming error and uses additional absolute tests on unscaled dual infeasibility, constraint violation and complementarity. The wrapper leaves those individual thresholds at Ipopt's defaults of $1$, $10^{-4}$ and $10^{-4}$ respectively. A value of $1$ for the first absolute check still has to be combined with the scaled overall error test.

The wrapper sets **acceptable_iter** to zero, disabling termination by repeated “acceptable” iterates. It sets **bound_relax_factor** to zero to avoid initial bound relaxation and represents fixed variables as constraints. It requests MUMPS dependency detection with right-hand sides for equality rows. These settings do not guarantee a successful solve.

Ipopt's iteration history includes the objective, its primal and dual infeasibilities and the barrier parameter. The internal dual infeasibility can involve scaling and slacks. For a common final report the worker recomputes two quantities directly from the submitted QP. Let

$$
C=\begin{bmatrix}I\\A\end{bmatrix},\quad
a=\begin{bmatrix}-\Delta\mathbf1\\l\end{bmatrix},\quad
b'=\begin{bmatrix}\Delta\mathbf1\\u\end{bmatrix}.
$$

Stack CasADi's signed variable and row multipliers as $\lambda$. With positive part $[x]_+=\max\{x,0\}$ applied componentwise, the reported errors are

$$
\begin{aligned}
R_{\mathrm p}&=\max\{\|[a-Cv]_+\|_\infty,\ \|[Cv-b']_+\|_\infty\},\\
R_{\mathrm d}&=\|Pv+q+C^T\lambda\|_\infty.
\end{aligned}
$$

These are feasibility and stationarity diagnostics. They omit a separate complementarity test. The success flag comes from the solver status. Equal numerical tolerances in Ipopt and ADMM can yield different final residuals. Compare the reported errors, accepted nonlinear costs, terminal motion, physical limits and replan times together.

## How WebAssembly runs the solve

The browser loads [CasADi 3.8.2 and Ipopt 3.14.19](../solver/ipopt-runtime/NOTICE.txt) in a local module worker. The JavaScript wrapper constructs a symbolic vector and maps $P,q,A$ into a CasADi expression graph. It converts row-major arrays to column-major form before reshaping and preserves structural zeros. The objective gradient is $Pv+q$, the constraint Jacobian is $A$, and the Lagrangian Hessian is $P$ because the constraints are affine.

A new solver instance receives the current matrices, bounds and zero correction. The worker copies the solution and multipliers into double-precision arrays, evaluates diagnostics and releases the temporary CasADi objects. Reusing the worker keeps the runtime available between calls. Each replan still incurs graph construction and linear algebra costs. The previous trajectory is shifted outside Ipopt. No previous barrier multipliers are supplied to the next QP.

The first call can include downloading and initializing the bundled modules. All optimization runs on the device. To assess whether this backend keeps up with the cart, compare the complete time required to issue each new command against the sample interval.

## Derivation and source code

[Wächter and Biegler](https://cepac.cheme.cmu.edu/pasi2011/library/biegler/ipopt.pdf) develop the primal–dual filter line search, regularization and restoration method. The [Ipopt options](https://coin-or.github.io/Ipopt/OPTIONS.html) and [iteration output](https://coin-or.github.io/Ipopt/OUTPUT.html) describe the precise termination and diagnostic conventions. The [CasADi solver interface](https://web.casadi.org/api/html/d4/d89/group__nlpsol.html) defines the inputs, multipliers and solver outputs.

The local implementation consists of the [Ipopt adapter](../solver/ipopt.js), [model validation and residual checks](../solver/model.js), [worker](../solver/worker.js) and [worker lifecycle](../solver/solve.js).
