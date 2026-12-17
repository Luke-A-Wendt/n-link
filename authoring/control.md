A cart has one motor and $n$ unactuated joints. A useful solution must put energy into the chain, bring the cart back, and remove the residual motion before the chain falls. The experiment uses a precomputed family of rest-to-rest paths as initial guides. The browser integrates a new, feasible trajectory and refines its controls using sequential quadratic programming (SQP).

## Decision variables and boundary data

Use $n\in\{1,\ldots,7\}$, $d=n+1$, and let $N+1$ be the requested number of state samples. A swing of duration $\tau$ has $N$ **force intervals**, each of duration $h=\tau/N$. In the notation of the [mechanics chapter](mechanics.html),

$$
 x_k=(p_k,\theta_k,v_k,\omega_k)\in\mathbf R^{2d},\qquad
 u_k\in\mathbf R,\quad k=0,\ldots,N-1.
$$

There is also a terminal state $x_N$. The scalar force $u_k$ acts on $[kh,(k+1)h)$. The signed cart velocity is $v_k$ and $\omega_k\in\mathbf R^n$ contains the absolute angular rates. We use SI units, radians from horizontal and **unwrapped angles**. In particular, an extra revolution at a joint is a $2\pi$ tracking error.

Let $\alpha$ be the selected initial tilt relative to hanging, $v_{\mathrm{in}}$ the initial cart velocity, and $p_g$ the target cart position. Write $\mathbf 1_n$ for the vector of ones. The boundary data are

$$
\begin{aligned}
 x_{\mathrm{in}}&=(0,(-\pi/2+\alpha)\mathbf 1_n,v_{\mathrm{in}},0_n),\\
 x_g&=(p_g,(\pi/2)\mathbf 1_n,0,0_n),\\
 \varepsilon&=(\varepsilon_p,\varepsilon_\theta\mathbf 1_n,
                 \varepsilon_v,\varepsilon_\omega\mathbf 1_n).
\end{aligned}
$$

The standard terminal limits are **2 mm** on cart position, **0.05° per link** on angle, **0.005 m/s** on cart speed and **0.005 rad/s per link** on angular rate. Every component must pass. An average angle across the chain could hide a single badly aligned joint.

## Full finite-horizon problem

Let $\tilde p_k,\tilde\theta_k$ be the sampled guide poses, ending at the requested goal. Define

$$
 g_k=(\tilde p_k,\tilde\theta_k,0,0_n),\quad
 e_k=x_k-g_k,\quad \|y\|_W^2=y^TWy,\quad
 \Delta u_k=u_k-u_{k-1}.
$$

The zero velocity entries matter. High velocity increases the objective even where the guide itself moves quickly. We use $u_{-1}=u_N=0$ when evaluating differences. The extra $u_N$ is a boundary convention, outside the $N$ decision variables.

$$
\begin{aligned}
\underset{x_0,\ldots,x_N,\ u_0,\ldots,u_{N-1}}{\operatorname{minimize}}\quad
&J_{\mathrm{OL}}(x,u)\\
\text{subject to}\quad
&x_0=x_{\mathrm{in}},\\
&x_{k+1}=F_h(x_k,u_k;1,1,0), &&0\le k<N,\\
&|u_k|\le U, &&0\le k<N,\\
&|\Delta u_k|\le h s_{\max}, &&0\le k\le N,\\
&|p|\le L,\quad |v|\le V,\quad\|\omega\|_\infty\le\Omega
 &&\text{at all checkpoints},\\
&-\varepsilon\le x_N-x_g\le \varepsilon .
\end{aligned}
$$

The transition $F_h$ uses the nominal nonlinear dynamics. The checkpoints include time zero, every state node and all interior RK4 substep endpoints. In the standard run there are $1+140\cdot5=701$ checks. Force and velocity limits are independent of the cost weights. The terminal penalty favors additional accuracy inside the box.

$$
\begin{aligned}
J_{\mathrm{OL}}
&=\frac h2\sum_{k=0}^{N-1}
 \left(\|e_k\|_{Q_o}^2+r_o u_k^2\right)
 +\frac{s_o}{2h}\sum_{k=0}^{N}(\Delta u_k)^2
 +\frac{1.5}{2}\|e_N\|_{Q_o}^2,\\
Q_o&=\operatorname{diag}(4,\ 24 I_n,\ 4w_v,\ 2w_v I_n),\\
r_o&=0.054w_u,\qquad s_o=0.0011w_s .
\end{aligned}
$$

The three adjustable multipliers $w_v,w_u,w_s$ start at one except in the three-link preset, where $w_v=3$ reduces a speed peak. They trade velocity, force and command smoothness against deviation from the reference pose. The force-rate penalty uses a discrete difference. The executed force is piecewise constant and may change at the boundaries. The position and velocity remain continuous through an ordinary force change. There is no final correction that teleports a joint to upright.

### Interpreting the cost and the limits

The integrated squared force $h\sum_k u_k^2$ has units $\mathrm{N}^2\mathrm{s}$. Its time-normalized square root is the RMS force. This is an effort proxy. Mechanical work is $\int u\dot p\,dt$ in joules. The [work identity](mechanics.html) explains why very low force and very low speed compete when the duration is fixed.

The standard lab bounds are $L=2.10+0.45n$ m, $V=3+0.75n$ m/s, $\Omega=6+0.95n$ rad/s, $U=22n+5$ N and $s_{\max}=130n$ N/s. They allow room for the feedback correction and intersample peaks. They are illustrative simulation bounds, with no hardware rating implied.

## Constructing a feasible start

The offline guides below supply the swing direction, timing, state and approximate input. If the mesh changes, cubic Hermite interpolation of positions uses the archived velocities as derivatives. The derivative is rescaled to the new swing duration. A nonzero cart target adds $p_g(3a^2-2a^3)$ to position at normalized time $a=k/N$. Averaging the archived held inputs over the new grid provides a draft force schedule.

Write the interpolated full state and input as $(\hat x_k,\hat u_k)$. These states include nonzero guide velocities. Define the local model and its **defect** by

$$
 A_k=F_x(\hat x_k,\hat u_k),\quad B_k=F_u(\hat x_k,\hat u_k),\quad
 d_k=F_h(\hat x_k,\hat u_k)-\hat x_{k+1}.
$$

A local quadratic tracking model uses $\delta x^+=A_k\delta x+B_k\delta u+d_k$, state weight $Q=\operatorname{diag}(16,100I_n,3I_d)$ and force weight $r=0.018$. To handle the last part of the swing we extend the guide with a stationary upright tail. For a quadratic value $V_{k+1}(z)=\tfrac12z^TPz+b^Tz+\text{constant}$ define

$$
\begin{aligned}
D_k &= hr+B_k^TPB_k,\qquad y=Pd_k+b,\\
K_k &=-D_k^{-1}B_k^TPA_k,\quad
 a_k=-D_k^{-1}B_k^Ty,\\
P_k &=hQ+A_k^TPA_k-D_kK_k^TK_k,\\
b_k &=A_k^T(y+PB_k a_k).
\end{aligned}
$$

The recursion starts at $P=1.5Q,b=0$ at the far end of the initialization tail. The controller rolls out $\hat u_k+a_k+K_k(x_k-\hat x_k)$ from the actual initial condition, projecting the force onto the interval allowed by magnitude and slew. If this fails, the code can refine the guide by repeated linear defect correction, damping aggressive corrections and trying several feedback strengths. The original objective reference stays fixed. Only a full nonlinear rollout that meets the endpoint and path tests can become the initial solution.

For example, the [three-link experiment](../planner.html?links=3) uses a 14 s swing, 141 state nodes and a 140-component input vector. Changing the mesh changes both the dynamics map and the finite-difference weights. Failure to construct a feasible start for a shorter duration does not establish infeasibility.

## From the nonlinear rollout to a QP

The online implementation uses single shooting. Eliminating the states by forward integration ensures that the trial path obeys the dynamics. Around the current feasible path $(x^i,u^i)$ the tangent equations are

$$
\delta x_0=0,\qquad
\delta x_{k+1}=A_k\delta x_k+B_k\delta u_k,\qquad
\delta u_k=K_k\delta x_k+v_k.
$$

In this section $v\in\mathbf R^N$ denotes the optimization **increment** in feedback coordinates. The cart velocity remains a component of $x$. This change of variables is lower triangular with unit diagonal. It suppresses the growth of long-horizon perturbations near unstable configurations. If $E_k$ selects entry $k$ of $v$, define

$$
X_0=0,\quad U_k=E_k+K_kX_k,\quad X_{k+1}=A_kX_k+B_kU_k.
$$

Then $\delta x_k=X_kv$ and $\delta u_k=U_kv$. Stack the square-root-weighted state, force, difference and terminal residuals into $b$. Let $D$ be their Jacobian with respect to $v$. Its rows use $X_k,U_k,U_k-U_{k-1}$, with $U_{-1}=U_N=0$. The Gauss–Newton subproblem is

$$
\begin{aligned}
\underset{v}{\operatorname{minimize}}\quad&
 \tfrac12\|b+Dv\|_2^2\\
\text{subject to}\quad& l\le Av\le u,\qquad
 -\Delta\mathbf1\le v\le\Delta\mathbf1 .
\end{aligned}
$$

For example, the slew row is $-h s_{\max}-\Delta u_k^i\le (U_k-U_{k-1})v\le h s_{\max}-\Delta u_k^i$. The terminal rows are $-\varepsilon-e_N^i\le X_Nv\le\varepsilon-e_N^i$. The QP linearizes node bounds. The full rollout additionally checks the substep bounds.

The solver receives $P=D^TD/\gamma$, $q=D^Tb/\gamma$, where $\gamma=\max_j (D^TD)_{jj}>0$. This is a positive constant scaling of the local objective after dropping its constant term. Rows implied by the trust box are removed using the [row norm test](admm.html). The default trust radius is 8 N. Choose [Ipopt](ipopt.html) or [ADMM](admm.html) for the same subproblem.

## Acceptance and stopping

Let $\hat v$ be the returned direction. For each trial length $\lambda$, roll out

$$
\begin{aligned}
\mathcal U_k&=[-U,U]\cap[u'_{k-1}-hs_{\max},u'_{k-1}+hs_{\max}],\\
u'_k&=\Pi_{\mathcal U_k}
 \left(u_k^i+\lambda \hat v_k+K_k(x'_k-x_k^i)\right),\\
x'_{k+1}&=F_h(x'_k,u'_k).
\end{aligned}
$$

The step starts at $\min(1,\Delta/\|\hat v\|_\infty)$ for a nonzero direction. The search halves the step up to ten times. A trial must meet every physical limit with $10^{-8}$ numerical slack and reduce cost by more than $10^{-10}(1+J^i)$. A failed search retains the previous feasible trajectory. A reduction at most $10^{-7}(1+J^i)$ triggers the small-change stop.

By default the nominal solve takes at most five SQP steps of at most 384 QP iterations each. QP residuals use a separate relative-plus-absolute threshold of $5\cdot10^{-4}$ in ADMM. Inexact directions are eligible for testing. The **Path verified** result describes feasibility. It does not certify stationarity or global optimality of this nonconvex problem.

The final independent check repeats each interval from its stored start, tests the initial state and rejects a maximum absolute component defect above $10^{-8}$. A second integration with twice the substep count estimates local integration sensitivity. This comparison can reveal discretization error even when the one-step defect is zero. It gives no continuous-time error bound.

<!-- guide -->

## Seven nominal solutions

The following comparison uses the same nonlinear integrator at 20 ms checkpoints. The baseline is the previous 9.9 s verified start. The new column uses the 14 s guide followed by up to five SQP steps per chain with Ipopt WASM solving the subproblems. Every returned trajectory passed the hard constraints. The longer horizon and additional rail travel are part of the change. This comparison measures the resulting motions, with no claim that one numerical method alone caused the improvement.

| Links | Earlier peak speed (m/s) | New peak speed (m/s) | Earlier RMS force (N) | New RMS force (N) | New max final angle error (°) |
|---:|---:|---:|---:|---:|---:|
| 1 | 2.900 | 2.210 | 5.77 | 3.41 | 0.0500 |
| 2 | 3.977 | 3.110 | 11.36 | 5.65 | 0.0500 |
| 3 | 3.458 | 3.443 | 16.18 | 11.36 | 0.0498 |
| 4 | 8.668 | 5.062 | 21.81 | 11.93 | 0.0077 |
| 5 | 14.757 | 5.306 | 135.39 | 22.13 | 0.0098 |
| 6 | 8.991 | 5.770 | 42.01 | 21.26 | 0.0056 |
| 7 | 14.908 | 5.987 | 56.93 | 28.00 | 0.0258 |

## Inspecting or reproducing the calculation

The [rollout and SQP implementation](../pendulum/control-model.js), [preset and independent audit](../pendulum/config.js), [reference generation notes](../authoring/guides/README.md) [guide data before optimization](../authoring/guides/comparison.csv) and [Ipopt verification script](../authoring/tests/deadlines.mjs) ship with the lab. For the relationship between single shooting, simultaneous state–control optimization and trajectory stabilization, see [MIT Underactuated Robotics, trajectory optimization](https://underactuated.mit.edu/trajopt.html).
