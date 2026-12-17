Between two measurements the controller must revise a whole sequence of forces. The alternating direction method of multipliers (ADMM) alternates between two operations on that sequence. One trades off motion error and control effort. The other enforces simple interval limits. The gap between the two tells us how much work remains.

## The problem at one replan

The outer solver linearizes the dynamics about a candidate trajectory. It eliminates the state increments, leaving one free correction per interval. With $p$ intervals and $m$ affine rows, the inner quadratic program (QP) is

$$
\begin{aligned}
\text{minimize}\quad & f(v)=\tfrac12 v^T P v + q^T v \\
\text{subject to}\quad & l\le Av\le u,\\
& -\Delta\mathbf{1}\le v\le\Delta\mathbf{1}.
\end{aligned}
$$

On this page $p$ is the QP dimension, $v\in\mathbb R^p$ contains corrections in feedback coordinates and $q$ is the linear cost vector. The columns of $A\in\mathbb R^{m\times p}$ describe how those corrections change force, force differences and predicted states. Here $u$ denotes an upper bound. The pendulum equations use $u_k$ for the physical force. The trust radius $\Delta$ caps each free correction. The Gauss–Newton matrix $P$ is positive semidefinite.

In the [finite planner](mpc.html) with $n$ links, each interval contributes two rows for force and slew, two for cart position and speed, and $n$ for angular rates. An MPC window of $H$ intervals therefore has $p=H$ and $m=(n+4)H$. With three links and 22 intervals there are 22 corrections and 154 two-sided rows. The initial open-loop problem adds $2(n+1)$ terminal-state rows and one row to limit the final change to zero force.

The nominal solver removes redundant bounds before worker dispatch. For a row $|a^T v + b| \leq B$ the triangle inequality gives $|a^T v+b|\leq |b| + \Delta\lVert a\rVert_1$ within the trust box. If this upper bound still fits after the variable term is enlarged by a factor $1+10^{-8}$, we can omit the row from the QP. The nonlinear simulation still checks every physical bound. This reduction has no effect on the MPC row count.

The [continuous controller](live.html#refining-future-commands) uses a different condensation. Each free move contributes three rows for force, slew and rail position. A 22-move window has 22 variables and 66 two-sided rows. Speed and angular rate enter the cost as soft constraints.

Both [Ipopt](ipopt.html) and ADMM receive this local model. A new observation changes the trajectory and generally changes the matrices. The previous plan supplies a shifted, feedback-corrected **trajectory warm start**. The new QP starts from $v^0=0$, which means “try that plan unchanged.”

## A box and a consistency equation

Stack the trust region and the affine limits. Write inequalities componentwise.

$$
C=\begin{bmatrix}I\\A\end{bmatrix},\quad
a=\begin{bmatrix}-\Delta\mathbf{1}\\l\end{bmatrix},\quad
b=\begin{bmatrix}\Delta\mathbf{1}\\u\end{bmatrix},\quad
a\le Cv\le b.
$$

A unit change in force and a unit change in cart speed can have very different numerical effects. The worker rescales each nonzero row by its reciprocal Euclidean norm. With $r=p+m$ rows, define

$$
S=\operatorname{diag}(s_1,\ldots,s_r),\qquad
s_i=\begin{cases}
1/\|C_{i,:}\|_2 & C_{i,:}\ne 0,\\
1 & C_{i,:}=0.
\end{cases}
$$

The identity rows retain unit scale. Let $D=SC$ and $\mathcal B=[Sa,Sb]$. The worker divides the quadratic and linear terms by the same positive number

$$
\gamma=\max\left\{\max_{i,j}|P_{ij}|,\ \max_i |q_i|\right\},
$$

using $\gamma=1$ when the maximum vanishes. Before dispatch, SQP has already divided both $P$ and $q$ by the largest diagonal entry of the unscaled Gauss–Newton matrix. Neither the feasible set for $v$ nor the minimizers change in exact arithmetic.

Introduce a copy $z\in\mathbb R^r$ of the scaled row values. With $I_{\mathcal B}$ equal to zero inside the box and $+\infty$ outside, the equivalent split problem is

$$
\begin{aligned}
\text{minimize}\quad & f(v)/\gamma+I_{\mathcal B}(z)\\
\text{subject to}\quad & Dv-z=0 .
\end{aligned}
$$

The equality is the only coupling. One variable carries all the quadratic geometry. The other needs only independent interval projections.

## What one iteration computes

Use a fixed penalty $\rho>0$ and a scaled multiplier $w=y/\rho$ for the equality. Completing the square gives the scaled augmented Lagrangian

$$
\begin{aligned}
L_\rho(v,z,w)={}&f(v)/\gamma+I_{\mathcal B}(z)\\
&+\tfrac{\rho}{2}\|Dv-z+w\|_2^2
-\tfrac{\rho}{2}\|w\|_2^2 .
\end{aligned}
$$

Initialize $z^0=\Pi_{\mathcal B}(Dv^0)$ and $w^0=0$. Minimizing over $v$ at fixed $z^j,w^j$ gives the normal equations

$$
\begin{aligned}
M&=P/\gamma+\rho D^T D,\\
M v^{j+1}&=-q/\gamma+\rho D^T(z^j-w^j).
\end{aligned}
$$

Since $D$ contains $I$, every vector $d$ satisfies $d^T M d\ge\rho\|d\|_2^2$. This makes the system positive definite even when $P$ has a null space. The CPU computes a Cholesky factor once per QP. Triangular solves produce an offset $c$ and a matrix $B$ satisfying

$$
Mc=-q/\gamma,\qquad MB=\rho D^T.
$$

Each subsequent pass uses only matrix–vector products and scalar operations. The browser applies over-relaxation with $\alpha=1.6$.

$$
\begin{aligned}
v^{j+1} &= c+B(z^j-w^j),\\
t^{j+1} &= \alpha Dv^{j+1}+(1-\alpha)z^j,\\
z^{j+1} &= \Pi_{\mathcal B}(t^{j+1}+w^j),\\
w^{j+1} &= w^j+t^{j+1}-z^{j+1}.
\end{aligned}
$$

The $i$th projection returns $\min\{s_i b_i,\max\{s_i a_i,t_i^{j+1}+w_i^j\}\}$. When a component hits its upper limit, the excess remains in $w_i^{j+1}$. That pressure feeds into the next quadratic update. The relaxation factor acts inside ADMM and is distinct from the outer trajectory line-search step.

A larger $\rho$ penalizes disagreement more heavily. A smaller value gives the quadratic cost more influence in the first passes. The fastest choice depends on the scaled model. Increasing $\rho$ can leave a small feasibility error alongside an appreciable stationarity error.

## A force limit in one dimension

Suppose a one-step quadratic model wants a correction of $1$, the trust interval is $[-2,2]$, and a force limit leaves room for only $0.5$. The same example appears in the [interior-point derivation](ipopt.html#one-active-limit).

$$
\begin{aligned}
\text{minimize}\quad & v^2-2v\\
\text{subject to}\quad & -2\le v\le 2,\qquad 2v\le 1 .
\end{aligned}
$$

Take $\rho=1$. Then $\gamma=2$, $D=(1,1)^T$, $M=3$, $c=1/3$ and $B=(1,1)/3$. From zero, the first correction is $v^1=1/3$. Relaxation sends both row values to $8/15$. The second hits its cap, so

$$
z^1=(8/15,\,1/2)^T,\qquad w^1=(0,\,1/30)^T.
$$

The next correction is $v^2=2/3$. It overshoots the limit even though the projected copy is feasible. The controller never sends these intermediate iterates to the simulated motor.

<figure style="margin:1.4rem 0"><div style="border:1px solid #333;border-radius:15px;background:#0b0b0b;overflow-x:auto"><svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 616 279" style="display:block;width:100%;min-width:445px;font-family:system-ui,sans-serif" role="img" aria-label="ADMM crosses the 0.5 cap at the second iteration and then oscillates toward it. The projected value stays at 0.5."><text x="22" y="29" font-size="15" fill="#ededed" text-anchor="start" font-weight="650">Quadratic iterate</text><text x="574" y="29" font-size="15" fill="#bbb" text-anchor="end" font-weight="650">Projected value 0.5</text><rect x="62" y="53" width="508" height="77" fill="#232323"/><path d="M62 201.2H570" stroke="#333"/><text x="51" y="206.2" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0.3</text><path d="M62 165.6H570" stroke="#333"/><text x="51" y="170.6" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0.4</text><path d="M62 130H570" stroke="#bbb" stroke-width="2" stroke-dasharray="6 5"/><text x="51" y="135" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0.5</text><path d="M62 94.4H570" stroke="#333"/><text x="51" y="99.4" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0.6</text><path d="M62 58.8H570" stroke="#333"/><text x="51" y="63.8" font-size="15" fill="#bbb" text-anchor="end" font-weight="400">0.7</text><text x="62" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">1</text><text x="108.18" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">2</text><text x="154.36" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">3</text><text x="200.55" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">4</text><text x="246.73" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">5</text><text x="292.91" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">6</text><text x="339.09" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">7</text><text x="385.27" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">8</text><text x="431.45" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">9</text><text x="477.64" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">10</text><text x="523.82" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">11</text><text x="570" y="232" font-size="15" fill="#bbb" text-anchor="middle" font-weight="400">12</text><text x="316" y="262" font-size="15" fill="#ededed" text-anchor="middle" font-weight="550">ADMM iteration</text><polyline points="62,189.33 108.18,70.67 154.36,77 200.55,123.83 246.73,140.96 292.91,135.95 339.09,129.6 385.27,128.33 431.45,129.43 477.64,130.2 523.82,130.22 570,130.04" fill="none" stroke="#fff" stroke-width="3" stroke-linejoin="round"/><circle cx="62" cy="189.33" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="108.18" cy="70.67" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="154.36" cy="77" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="200.55" cy="123.83" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="246.73" cy="140.96" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="292.91" cy="135.95" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="339.09" cy="129.6" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="385.27" cy="128.33" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="431.45" cy="129.43" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="477.64" cy="130.2" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="523.82" cy="130.22" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/><circle cx="570" cy="130.04" r="5.4" fill="#fff" stroke="#0b0b0b" stroke-width="2"/></svg></div><figcaption style="font-size:.92rem;line-height:1.5;color:#bbb;margin-top:.55rem">First 12 ADMM iterates. The dotted line is both the limit and the projected value of the second scaled row. Points above the line violate the original inequality.</figcaption></figure>

At the solution $v^\star=1/2$ the original row multiplier is $1/2$, since $2v^\star-2+2(1/2)=0$. The projection acts on the copy $z$. Feasibility of the primal iterate $v$ must still be checked.

## Residuals and the stopping rule

At a solution the row values must agree and the cost gradient must balance forces from active limits. In the submitted QP's units, recover the signed multipliers as

$$
\lambda=\gamma\rho S w=
\begin{bmatrix}\lambda_{\mathrm{box}}\\\lambda_{\mathrm{row}}\end{bmatrix}.
$$

An upper limit has a nonnegative multiplier, a lower limit a nonpositive one. Interior rows have zero multiplier. Define $[x]_+$ componentwise as $\max\{0,x\}$. The worker evaluates

$$
\begin{aligned}
R_{\mathrm p}&=\max\{\|[a-Cv]_+\|_\infty,\ \|[Cv-b]_+\|_\infty\},\\
R_{\mathrm d}&=\|Pv+q+C^T\lambda\|_\infty,\\
R_{\mathrm s}&=\|S^{-1}(Dv-z)\|_\infty .
\end{aligned}
$$

**Primal** measures the worst bound violation. **Dual** measures stationarity directly, using the original affine rows. **Split** measures how far the quadratic iterate is from its projected copy. A small primal residual alone is compatible with a poor search direction.

For an ordinary iterate, projection gives $w\in N_{\mathcal B}(z)$, the outward normal cone at $z$. Indeed $z=\Pi_{\mathcal B}(z+w)$. For difficult problems the worker also tests averages of late iterates. Averaging can break this relation, so an averaged candidate must pass an extra test

$$
R_{\mathrm n}=\|S^{-1}\big(Dv-\Pi_{\mathcal B}(Dv+w)\big)\|_\infty .
$$

For ordinary iterates the code sets $R_{\mathrm n}=0$. With tolerance $\epsilon$, the exact scaling used by this implementation is

$$
\begin{aligned}
s_{\mathrm p}&=\max\{1,\|Cv\|_\infty\},\\
s_{\mathrm d}&=\max\{1,\|Pv\|_\infty,\|q\|_\infty,\|\lambda_{\mathrm{box}}\|_\infty\},\\
\max\{R_{\mathrm p},R_{\mathrm s},R_{\mathrm n}\}&\le\epsilon(1+s_{\mathrm p}),\\
R_{\mathrm d}&\le\epsilon(1+s_{\mathrm d}).
\end{aligned}
$$

The stationarity residual includes both multiplier blocks, while its scale includes only the bound multipliers. All conditions apply to the subproblem submitted to the worker. Positional and angular tolerances are checked separately on the nonlinear motion.

On the [live page](../index.html), the worker checks after 32 iterations and then every 64, always checking at the iteration cap. With the default cap of 64 this gives one or two readbacks. The [planner](../planner.html) checks after iterations 1, 5, 9 and 13, then every 24 iterations or at the cap. Starting at iteration 250 it may average groups of up to 24 unsuccessful **checkpoints**. It tests an average once the group has at least three members. A capped solve returns an inexact direction. Any accepted trajectory must still pass the nonlinear rollout and descent tests.

## Running the iterations on the GPU

Preparing the dense map costs on the order of $p^3+r p^2$ operations for one QP. Each subsequent iteration costs on the order of $rp$. The matrices $B,D$ alone occupy $8rp$ bytes in single precision. The worker builds the factorization and triangular solves in double precision using the stored single-precision $D$. Iterative buffers and affine maps use 32-bit floats. Near a tight tolerance, multiply-add rounding and readback cadence can change which checkpoint passes.

The GPU computes every primal, projection and dual update. A local worker assembles the coefficients once per subproblem and checks the returned iterates. The CPU solver available in this experiment is [Ipopt](ipopt.html).

- **WebGPU** uses a fused kernel for up to 64 primal variables and 640 split rows on compatible devices. Live horizons fit these dimensions. With $p$ free moves, the live problem has $p$ primal directions and $4p$ split rows, including the variable bounds. At seven links and 48 moves this is $48$ by $192$. A workgroup of 128 threads keeps the iterates in 5.25 KiB of shared memory. Barriers separate the primal evaluation and row projections. A whole block of iterations runs in one dispatch. A paired compute kernel handles larger matrices and adapters with tighter limits.
- **WebGL 2** uses two vertex shaders with transform feedback. The first writes one primal value per output vertex. The second writes the split and dual values. Pixel unpack buffers carry each output into a texture for the next pass without a JavaScript readback between iterations. This path works without floating-point color attachments.

For repeated problems of the same size, both paths reuse buffers and update their contents. WebGPU can retain up to four small allocations. WebGL keeps one spare set. A worker can send the graphics commands through a local message bridge when the browser exposes a graphics context only on the window.

## Checking the device

Automatic selection tries WebGPU and then WebGL 2. A recognized software or fallback adapter is rejected, including with a manual graphics selection. A browser may conceal the adapter identity. The startup test checks that the graphics kernel runs and returns the correct solution to

$$
\begin{aligned}
 \underset{v\in\mathbf R^2}{\operatorname{minimize}}\quad&
 \tfrac12 v^T\begin{bmatrix}2&-1\\-1&2\end{bmatrix}v
 -\begin{bmatrix}1.25&0.50\end{bmatrix}v\\
 \text{subject to}\quad&-2\mathbf 1\preceq v\preceq 2\mathbf 1,\quad
 -3\le v_1+v_2\le 1.25 .
\end{aligned}
$$

The unconstrained minimum $(1,0.75)$ violates the upper row. At $v^\star=(0.75,0.50)$, the gradient is $(-0.25,-0.25)$ and the upper row multiplier is $0.25$. This satisfies the KKT conditions and positive definiteness gives uniqueness. A candidate must pass the solver convergence checks at tolerance $10^{-5}$, be within $10^{-3}$ in each coordinate and report the expected kernel and a completed readback.

Open **Config → Solver** on the live page to see the adapter and kernel. **Controller activity** counts on-time GPU QPs, the iterations for those solves and the number of readbacks. The check itself is excluded. If both graphics paths fail, the controller continues estimating the state and running nonlinear MPC without worker QPs. Choose **Retry GPU** to repeat device selection, or explicitly select **Ipopt** to solve on the CPU.

## Can a replan meet the clock?

For a sample period $h$ seconds, the computation budget is $1000h$ milliseconds. At $h=0.1$ that is 100 ms. Include estimation, shifting the plan, linearization, each fresh QP setup, iterations, communication and the candidate rollouts. Rendering and browser scheduling can further delay what appears on screen.

At a short horizon, setup and readback costs can dominate the arithmetic. A longer horizon exposes more parallel work but raises the cost of building the dense map on the CPU. The next MPC window depends on the next observation, so the browser cannot solve all future windows in parallel.

Compare the same chain, horizon, noise seed and tolerance. Check the slowest replans, missed deadlines, final errors and constraint violations together. A low average solve time cannot establish a hard real-time guarantee. A deadline met by an inaccurate step is useful only if the resulting motion also passes the controller's checks.

## Derivation and source code

[Boyd, Parikh, Chu, Peleato and Eckstein](https://web.stanford.edu/~boyd/papers/admm_distr_stats.html) derive scaled ADMM and its residuals in §§3.1–3.3 and explain over-relaxation in §3.4.3. Their [ADMM resources](https://web.stanford.edu/~boyd/admm.html) collect related implementations. The scaling, checkpoint schedule and timing policy here belong to this lab.

Read the implementation in [ADMM preparation and checks](../solver/admm.js), [WebGPU kernels](../solver/webgpu.js), [WebGL 2 kernels](../solver/webgl.js) and [worker selection](../solver/worker.js).
