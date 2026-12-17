Open [five links](../index.html?links=5&seed=1024) and watch the dashed forecast. Drag a joint and release it midway through a swing. The line changes when the next observation arrives. The solid trail records where the real tip has been. The camera stays centered on $p=0$. On phones the view fits the cart at both stops and the full vertical chain. A horizontal swing at the edge can extend outside the frame.

The [velocity observer](live.html#velocity-observer) reconstructs the rates from positions, angles and the known input history. Turn it off for direct velocity readings.

## One objective for every state

The [finite planner](../planner.html) studies tracking a particular swing. The [live experiment](../index.html) asks a different question. **Given the motion right now, which forces will bring the entire chain close to rest above the cart?** The controller asks that same question while hanging, rotating, falling and balancing. It never reads a swing file, chooses a playback time or waits for the chain to settle.

In the [mechanical model](mechanics.html), let $x=(p,\theta,v,\omega)$, with cart position $p$, absolute angles measured from the positive horizontal, cart velocity $v$ and angular velocities $\omega$. At the start we know $x_d$ exactly. The desired equilibrium is $x_g$ up to an independent whole turn of each link.

$$
 x_d=(0,-(\pi/2)\mathbf 1_n,0,0_n),\qquad
 x_g=(0,(\pi/2)\mathbf 1_n,0,0_n).
$$

The estimator keeps angles unwrapped. Only the cost and the displayed tilt use the shortest angular distance. Write

$$
 W(a)=a-2\pi\left\lfloor \frac{a}{2\pi}+\frac12\right\rfloor,\quad
 e(x)=(p,W(\theta-(\pi/2)\mathbf 1_n),v,\omega).
$$

At an antipode either turn is equally short. The squared error has a corner there. We use the branch selected by $W$ for a local derivative and test actual nonlinear trajectories in both directions over successive proposals.

Every $h=0.10$ s the controller receives a state estimate $\hat x_k$, parameter estimate $\hat\beta_k$ and the previous delivered force $a_{k-1}$, initially zero. Its integration map $F_h$ holds one command constant and takes RK4 substeps of at most 20 ms. The horizon $N$ is 36 moves for one through three links, 38 for four or five, 45 for six and 50 for seven. The horizon always moves forward one sample. Its duration is independent of how long the chain takes to swing up.

### The nonlinear program

Use $i$ for the local prediction index and $k$ for the actual sensor sample. With $z_i$ the predicted state and $u_i$ the requested motor force, the live problem is

$$
\begin{aligned}
\operatorname{minimize}_{z,u}\quad &
 J=\sum_{i=0}^{N-1}\ell(z_i,u_i)+\ell_f(z_N)\\
\text{subject to}\quad &
 z_0=\hat x_k,\qquad u_{-1}=a_{k-1},\\
 &z_{i+1}=F_h(z_i,u_i;\hat\beta_k),\\
 & |u_i|\le U,\qquad |u_i-u_{i-1}|\le hD,\qquad i=0,\ldots,N-1.
\end{aligned}
$$

Let $L=2.1+0.45n$ m, $V=3+0.75n$ m/s, $\Omega=6+0.95n$ rad/s, $U=22n+5$ N and $D=130n$ N/s. For a nonnegative threshold $b$ write $r_b(t)=t-\Pi_{[-b,b]}(t)$. Define

$$
\begin{aligned}
C(x)&=32\,r_{L-0.25}(p)^2+3.2\,r_{0.8V}(v)^2
     +3.2\sum_{j=1}^n r_{0.9\Omega}(\omega_j)^2,\\
Q&=\operatorname{diag}(0.5,I_n,0.05,0.04 I_n),\qquad R=0.002/n,\\
Q_f&=\operatorname{diag}(4,8 I_n,1.6,1.28 I_n),\\
\ell(x,u)&=\tfrac12(e(x)^T Q e(x)+C(x)+R u^2),\\
\ell_f(x)&=\tfrac12(e(x)^T Q_f e(x)+8 C(x)).
\end{aligned}
$$

These are numerical weights on SI coordinates. The terminal velocity weights are 32 times their running values. They make flying past upright at high speed expensive. Reaching upright by the last sample is a preference, so a distant or fast initial state still admits a motor plan. A short loss of height may give the cart room to reverse, change the relative phases of the links and lift them together.

Force and slew are hard bounds. Position and speed penalties start before their nominal limits. Prediction uses free flight, so an extreme impulse can put the forecast outside the track. The physical plant always enforces [inelastic rail contact](mechanics.html#cart-and-tip-impulses). The next solve starts from the new estimate. No simulated state is replaced by an optimizer state.

## Finding a swing from the current motion

A stationary vertical chain has no preferred horizontal direction. And even a good plan from one instant ago can point the wrong way after a push. The optimizer compares candidates by simulating them from a common $\hat x_k$ and evaluating $J$.

1. Shift the previous controls and feedback matrices forward one sample. At stage $i<N-1$ try $\bar u_{i+1}+K_{i+1}(z_i-\bar z_{i+1})$, with zero appended at the end. The first update starts with zero requests.
2. Generate alternative cart motions and convert them to forces using the current simulated state. Try eight on the first update or when the shifted forecast fails the numerical screen, then one per ordinary update. Keep the lowest-cost rollout.
3. Improve this candidate with four iterative linear quadratic regulator (iLQR) passes on the first call and two thereafter. Apply just the first command. The worker can improve the unexecuted tail while the motor holds that command.

Each trial command is projected onto

$$
\mathcal U_i=[-U,U]\cap[u_{i-1}-hD,u_{i-1}+hD].
$$

For a cart proposal draw three fresh independent uniforms $\xi_1,\xi_2,\xi_3$ from a separate seeded stream. Set

$$
 \nu=\frac{1.4+3\xi_1}{\sqrt n},\qquad
 A=(0.2+0.8\xi_2)\min(0.8L,V/\nu),\qquad
 \phi=2\pi\xi_3 .
$$

Take $p_r(t)=A\sin(\nu t+\phi)$ with $t=ih$. At each simulated state $z$ define the desired cart acceleration

$$
 b=-\nu^2p_r+5(p_r-p)+4(\dot p_r-v).
$$

If $M$ is the generalized inertia matrix and $e_1$ selects the cart, the instantaneous acceleration under force $u$ is $\ddot p(z,0)+(e_1^T M^{-1}e_1)u$. Solving this scalar equation supplies a candidate

$$
 u=\Pi_{\mathcal U_i}\left(\frac{b-\ddot p(z,0)}{e_1^T M^{-1} e_1}\right).
$$

The sinusoid only supplies a starting guess. Even that guess depends on velocity and link geometry. A proposal that loses to the shifted plan changes nothing. The search does not add random kicks to the plant. At balance the shifted controls are usually much cheaper than an exploratory cart motion.

The search abandons trials whose accumulated nonnegative cost already exceeds the incumbent. It also screens out nonfinite states, speeds beyond 200 in SI coordinates and cart predictions beyond $2L$. If all guesses fail it tries a zero-request rollout with the cart screen lifted. This keeps planning active even if the next rail impact is inevitable. Extreme numerical instability can still interrupt integration.

## The backward pass

Let $(\bar z_i,\bar u_i)$ be the best current simulation. Differentiate its discrete dynamics to obtain $A_i,B_i$ and propagate the local variations by

$$
 \delta z_{i+1}=A_i\delta z_i+B_i\delta u_i,\qquad\delta z_0=0.
$$

Let $g_i$ and $G_i$ denote the state gradient and diagonal Hessian of the cost on the chosen angular branch. A term $\gamma r_b(t)^2/2$ adds $\gamma r_b(t)$ to the gradient and $\gamma$ to the curvature when $|t|>b$. Start with $P_N=G_N$, $p_N=g_N$ from the terminal cost. At stage $i$, abbreviate $P=P_{i+1}$, $p=p_{i+1}$, $A=A_i$, $B=B_i$. Add $\lambda(\delta u_i)^2/2$ to regularize the local step, then compute

$$
\begin{aligned}
 \eta_i &=R+\lambda+B^T P B,\qquad \nu_i=R\bar u_i+B^T p,\\
 K_i &=-B^T P A/\eta_i,\qquad k_i=-\nu_i/\eta_i,\\
 P_i &=G_i+A^T P A-\eta_i K_i^T K_i,\\
 p_i &=g_i+A^T p+K_i^T \nu_i .
\end{aligned}
$$

These formulas follow by minimizing a scalar quadratic in $\delta u_i$. Here $p_i$ is a cost gradient, distinct from cart position. The update uses the first derivatives of the nonlinear dynamics. It omits second derivatives of $F_h$. Forward simulation tries

$$
 u_i'=\Pi_{\mathcal U_i'}\left(
 \bar u_i+\alpha k_i+K_i(z_i'-\bar z_i)\right),
 \qquad \alpha\in\{1,1/2,\ldots,1/64\}.
$$

The projection uses the preceding trial force. Accept the first strict reduction in the full nonlinear $J$. If there is none, retain the incumbent. Start each sample with $\lambda=0.0002$, multiply by $0.7$ on success or $5$ on failure. This is a local finite-budget optimization. It cannot guarantee global swing-up or stability, and reducing one window's cost does not guarantee descent across different observations.

## Refining future commands

The current request $u_0$ is already in use. The worker starts at $i=1$ and optimizes the next $m$ **free corrections**. Recompute the backward pass about the current best trajectory with $\lambda=0.0002$. Introduce $v_i$ by

$$
 \delta u_i=K_i\delta z_i+v_i,\qquad
 v_0=0,\qquad v_i=0\quad(i>m).
$$

The feedback still acts beyond $m$. Completing the square in the regularized quadratic model makes all cross terms between the free corrections vanish. With $v=(v_1,\ldots,v_m)$ the worker solves

$$
\begin{aligned}
 \operatorname{minimize}_{v}\quad&
 \frac{1}{\eta_{\max}}\sum_{i=1}^m(\tfrac12\eta_i v_i^2+\nu_i v_i)\\
 \text{subject to}\quad&
 -8\mathbf1\le v\le 8\mathbf1,\qquad l\le A_{\mathrm{qp}}v\le u,
\end{aligned}
$$

where $\eta_{\max}=\max_{1\le i\le m}\eta_i$. The positive scaling preserves minimizers. The quadratic remains coupled through the constraints. To form them, write $\delta z_i=X_iv$ and $\delta u_i=U_iv$, with $X_1=0$ and $U_0=0$. For $i=1,\ldots,m$ use

$$
 U_i=K_iX_i+e_i^T,\qquad X_{i+1}=A_iX_i+B_iU_i .
$$

Here $e_i$ selects correction $i$. Stack three rows per move. For a row $r$, baseline $b$ and bound $B$, use $l=\min(0,-B-b)$ and $u=\max(0,B-b)$.

| Quantity | $r$ | $b$ | $B$ |
|:--|:--|:--|:--|
| Force | $U_i$ | $\bar u_i$ | $U$ |
| Force increment | $U_i-U_{i-1}$ | $\bar u_i-\bar u_{i-1}$ | $hD$ |
| Cart position | $e_1^TX_{i+1}$ | $\bar z_{i+1,1}$ | $L$ |

This convention keeps the zero correction feasible. If the baseline already crosses a rail, the linearized row allows the same overrun but forbids worsening it. Rows cover the selected moves only. The terminal cost and all later stages contribute through the backward recursion. The [independent check](../authoring/tests/condense.mjs) reconstructs the same model from the responses to individual force pulses.

The worker returns a direction using [GPU ADMM](admm.html) or [CPU Ipopt](ipopt.html). Clip each component to the trust box and use the same forward line search with $v_i$ in place of $k_i$. Even an inexact solution must improve the nonlinear cost before it can affect the next plan. Only an on-time improvement is carried forward. At the next observation the shifted sequence competes again, including after a fall.

## Timing and status

The page starts planning while it [checks graphics support](admm.html#checking-the-device). The browser runs simulation, estimation, iLQR, QP construction and acceptance locally on the CPU. The graphics kernels perform ADMM iterations. With no usable GPU the nonlinear optimizer continues alone until you explicitly choose **CPU · Ipopt WASM**. There is no CPU implementation of ADMM in this loop.

The QP normally covers $m=22$ moves. If three of the last six reports exceed 70% of the sample interval, after at least four reports, Auto shortens the QP to 13 moves for 12 updates and limits GPU iterations to 16. Persistent load can extend that reduction. **Config → Solver** can fix the move count and iteration cap. The free count never exceeds $N-1$. The nonlinear prediction horizon stays the same under load.

Only one solver request can be outstanding. A result that misses the boundary is discarded. A busy worker can finish in the background while new local plans continue. The time display includes estimation, nonlinear planning and, when active, the worker and its acceptance check. The p95 statistic uses up to 240 solver reports including timeouts. Browser stalls can slow simulated time. Compare the actual command rate with the 10 Hz target.

**Balancing** means four consecutive estimates with worst tilt below $2^\circ$, cart speed below $0.4$ m/s and every angular speed below $0.45$ rad/s. Otherwise **Stabilizing** means worst tilt below $15^\circ$, and **Swing-up** covers the remaining configurations. These labels describe the state. They never switch the objective or the controller.

## Applying an impulse

Drag the cart, an intermediate joint or the free tip. The point selected when the gesture starts remains the target as the chain moves. The arrow shows the direction and relative size of the impulse applied at release. The plant keeps moving while you aim. For a precise comparison, **Pause** first, apply the impulse and resume. The last impulse is recorded in **Config → Live values**.

For a pointer displacement $(\Delta X,\Delta Y)$ in screen pixels, define $d=(\Delta X,-\Delta Y)$ at a link node and $d=(\Delta X,0)$ at the cart. Write $W$ for the display width of the simulation in pixels and $L=\min(210,0.42W)$. When the pointer moves at least seven pixels and $d\ne 0$, the impulse in N·s is

$$
 j=12\min\left(1,\frac{\lVert d\rVert_2}{L}\right)^2
 \frac{d}{\lVert d\rVert_2}.
$$

At half the available pull distance the impulse is 3 N·s. Short pulls give fine control over small disturbances. A purely vertical drag on the cart supplies no impulse. A tap with less than seven pixels of movement gives a fixed rightward impulse of 1.5 N·s. You can also focus a node with Tab and press an arrow key for 1.5 N·s in that direction. Hold Shift for 4.5 N·s. The cart accepts left and right.

The [impulse and rail equations](mechanics.html#cart-and-tip-impulses) show how the node Jacobian converts this impulse into generalized momentum. Positions stay continuous at impact. A large hit can exceed the prediction speed limits. The plant retains the actual velocity, and **Config → Controller activity** counts these samples. Rail stops are inelastic contacts.

<!-- instruments -->

A nonzero **state** deviation on position or angle deliberately injects a position or angle jump once per control step. Set these deviations to zero for continuous positions and disturb the velocity channels instead. Sensor deviations never directly move the plant. Changing the length ratio alters the geometry immediately.

## How often does the chain reach upright?

Each trial starts hanging with the same nonzero noise amplitudes, position filtering and model adaptation enabled, and no pushes. For 20 simulated seconds measure the **physical** state after every command. A sample counts when every link is within $2^\circ$ of upright, regardless of cart speed. A reach takes one sample. A two-second hold needs 20 consecutive samples. Time inside the band can include several separate visits.

Each mode was tested on the same five seeds. The table counts successful trials and reports the mean time inside the band over the full 20 seconds.

| Links | Observer | Reached | Held 2 s | Held 5 s | Mean inside |
|--:|:--|--:|--:|--:|--:|
| 1 | On | 5/5 | 5/5 | 5/5 | 15.34 s |
| 1 | Off | 5/5 | 5/5 | 5/5 | 15.36 s |
| 2 | On | 5/5 | 5/5 | 5/5 | 15.38 s |
| 2 | Off | 5/5 | 5/5 | 5/5 | 15.38 s |
| 3 | On | 5/5 | 5/5 | 5/5 | 14.94 s |
| 3 | Off | 5/5 | 5/5 | 5/5 | 14.92 s |
| 4 | On | 5/5 | 5/5 | 5/5 | 12.70 s |
| 4 | Off | 5/5 | 5/5 | 4/5 | 8.90 s |
| 5 | On | 4/5 | 0/5 | 0/5 | 4.28 s |
| 5 | Off | 4/5 | 2/5 | 0/5 | 5.12 s |
| 6 | On | 0/5 | 0/5 | 0/5 | 0.00 s |
| 6 | Off | 0/5 | 0/5 | 0/5 | 0.00 s |
| 7 | On | 0/5 | 0/5 | 0/5 | 0.00 s |
| 7 | Off | 0/5 | 0/5 | 0/5 | 0.00 s |

Four links held for at least five seconds in all five observer trials and four direct-sensor trials. With five links, both modes reached the band four times in five trials. The best consecutive hold was 1.9 s with the observer and 2.8 s with direct sensors. One actuator has to coordinate more modes as the chain grows. Position-only estimation also needs time to detect unexpected velocity changes. These small samples describe closed-loop behavior and do not establish that one measurement choice is generally superior.

Run the [trial script](../authoring/tests/profile.mjs) from the site root with **node authoring/tests/profile.mjs 5 --observer** for the live default. Omit **--observer** for direct sensors. Both runs use seeds 1024–1028 and local nonlinear MPC in Node, with no worker corrections or timing variation. Add **--ipopt** to wait for every Ipopt correction. The [paired impulse test](../authoring/tests/swing.mjs) checks whether changing the sign of one impulse changes the subsequent controller decisions. See the [optimizer](../pendulum/swing.js) and the [measurement and control loop](../pendulum/continuous.js) for the implementation.
