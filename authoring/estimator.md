## How the MPC horizon accounts for later motion

A short window may end while the cart is still building momentum. A small angular error in an unstable direction can be much more expensive to correct later than the same error in a stable direction. The terminal term estimates this difference using one backward Riccati sweep when the optimized swing becomes available.

### A local value function

Write $s=2(n+1)$ and let $(\bar x_k,\bar u_k)$ denote the verified open-loop solution. Extend it after the final swing node by the exact upright target and zero force. On the swing, linearize the **nominal** discrete dynamics along this solution. From $k=N$ onward, use the upright equilibrium linearization. For a hypothetical deviation $z$ and force correction $\alpha$, the homogeneous error model is

$$
z^+ = A_k z + B_k\alpha,\qquad
A_k\in\mathbf R^{s\times s},\quad B_k\in\mathbf R^{s\times 1}.
$$

If $T$ denotes the number of applied commands including the hold, the extended reference ends at $M=\max(2N+\lceil 2/h\rceil,T+H)$. This leaves at least one full prediction window at every replan. Set $Q=\operatorname{diag}(16,100I_n,3I_{n+1})$, $r=0.018$, and $S_M=1.5Q$. The auxiliary tail uses the unconstrained quadratic regulator

$$
V_k(z)=\min_{\alpha\in\mathbf R}
\left\{
\frac{h}{2}\left(z^T Q z+r\alpha^2\right)
+V_{k+1}(A_k z+B_k\alpha)
\right\},
\qquad V_M(z)=\frac12 z^T S_M z.
$$

This approximation omits nonlinear effects, bounds, reference defects and force-rate cost **beyond** the window. The online solve still includes the physical limits and smoothing cost throughout its window. Minimizing the scalar quadratic in $\alpha$ gives

$$
\begin{aligned}
d_k&=hr+B_k^T S_{k+1} B_k,\\
K_k&=-d_k^{-1} B_k^T S_{k+1} A_k,\\
S_k&=hQ+A_k^T S_{k+1} A_k-d_k K_k^T K_k,\\
V_k(z)&=\tfrac12 z^T S_k z .
\end{aligned}
$$

Here $d_k>0$, $K_k\in\mathbf R^{1\times s}$ and $S_k\in\mathbf S_+^s$. The feedback correction for this auxiliary problem is $K_k z$. Storing the matrices and gains costs $O(Ms^2)$ memory. They stay fixed as model estimates change.

### Contribution to the condensed QP

At step $t$, use $e=x_{t+H}-\bar x_{t+H}$ and $S=S_{t+H}$. For sensitivity $X\in\mathbf R^{s\times H}$ with respect to the $H$ free force increments $v$, the local terminal approximation expands to

$$
\tfrac12(e+Xv)^T S(e+Xv)
=\tfrac12e^T S e+(X^T S e)^T v
+\tfrac12 v^T X^T S X v .
$$

The linear vector gains $X^T S e$ and the Hessian gains $X^T S X$ before scaling the QP. The nonlinear acceptance test re-evaluates $\tfrac12 e^T S e$ at the candidate's actual terminal error. This term replaces the nominal endpoint penalty in tracking mode. The Riccati approximation does not certify closed-loop stability under disturbances or input saturation.

## Disturbances and state estimation

The controller starts with a known hanging configuration. After the first command it sees noisy instruments and a readback of the applied force. The simulator keeps a separate copy of the physical state. That copy produces the sensor readings, the performance plots and a limit check. It never initializes a new optimization window.

### What changes between planning and execution

Let $\beta=(\mu,\lambda,b)$ contain the tip mass ratio, rod length ratio and viscous cart drag coefficient. The nominal parameters are $\beta_0=(1,1,0)$. The actual parameters $\beta_\star$ are constant over a run. A length change scales every link, and the inertia ratio is $\mu\lambda^2$.

The controller requests force $u_k$. With force limit $U$, slew limit $s_{\max}$ and previous applied force $u_{k-1}^{\mathrm{act}}$, define

$$
\begin{aligned}
I_k &= [-U,U]\cap [u_{k-1}^{\mathrm{act}}-hs_{\max},u_{k-1}^{\mathrm{act}}+hs_{\max}],\qquad u_{-1}^{\mathrm{act}}=0,\\
\eta_k &\sim \mathcal N(0,\sigma_u^2),\\
u_k^{\mathrm{act}} &= \Pi_{I_k}(u_k+\eta_k).
\end{aligned}
$$

Projection onto an interval is scalar clipping. Even after input noise, the applied sequence satisfies both actuator bounds. The difference $u_k^{\mathrm{act}}-u_k$ need not be Gaussian near a limit. The next solve uses $u_k^{\mathrm{act}}$ for the first slew constraint.

With $d=n+1$, order $x=(p,\theta_1,\ldots,\theta_n,v,\omega_1,\ldots,\omega_n)$. Let $b_w\in\mathbf R_+^{2d}$ collect the state diffusion amplitudes and let $b_y\in\mathbf R_+^{2d}$ collect the sensor standard deviations. Write $D(z)=\operatorname{diag}(z)$. Independent standard normal vectors $z_k^w,z_k^y\in\mathbf R^{2d}$ give

$$
\begin{aligned}
w_k &= \sqrt h\,D(b_w)z_k^w,\\
x_{k+1} &= F_h(x_k,u_k^{\mathrm{act}};\beta_\star)+w_k+e_{d+1}j_k,\\
W&=\operatorname{cov}(w_k)=hD(b_w)^2,\\
y_k &= x_k + D(b_y)z_k^y,\qquad R=D(b_y)^2.
\end{aligned}
$$

Here $e_{d+1}$ is the unit vector for cart speed under one-based indexing. The optional planner push $j_k$ adds a prescribed velocity in m/s at a boundary. A live tap instead changes momentum at its event time. Positions and angles can have small direct state increments. Set their diffusion amplitudes to zero to keep those coordinates continuous.

Each instrument reports an unwrapped coordinate or rate. The planner shares each angular setting across links, with separate draws for every link and separate scales for angles and rates. The interface uses degrees for angular settings. The model converts these to radians before forming covariances. The known initial condition needs no sensor reading.

The fixed-command comparison requests the open-loop forces and then zero. It shares the parameter mismatch, actuator draws, state draws and push with the controlled run. It ignores the instruments. The two actuators clip independently because their preceding delivered forces can differ.

### An extended Kalman filter that also estimates the plant

The augmented state $\xi=(x,\beta)$ has dimension $2d+3$. For seven links it has 19 components. With filtering enabled, every new observation can correct both motion and model parameters. The forecast model for the upcoming optimization window uses the updated parameter estimate. The swing reference and the nominal feedback gains remain fixed. This is a certainty-equivalent approximation to control under uncertainty.

The estimator starts at $(x_0,\beta_0)$ with zero initial state covariance and independent parameter uncertainties of $0.05$, $0.03$ and $0.08$ in the three parameter units. From estimate $\hat\xi_{k-1}$ and covariance $P_{k-1}$, predict

$$
\begin{aligned}
f(\xi,a)&=(F_h(x,a;\beta),\beta),\\
\hat\xi_k^-&=f(\hat\xi_{k-1},u_{k-1}^{\mathrm{act}}),\\
G_k&=\begin{bmatrix}
\partial_x F_h & \partial_\beta F_h\\
0&I_3
\end{bmatrix},\\
P_k^-&=G_kP_{k-1}G_k^T+
\operatorname{diag}(W+10^{-16}I_{2d},0_{3\times3}).
\end{aligned}
$$

The state Jacobian differentiates the integration stages. Each parameter column uses a forward difference of $10^{-5}$ in that parameter. The small diagonal term regularizes noiseless observations. Applied force is known by readback, so the covariance prediction omits an additional actuator uncertainty term.

With $C=[I_{2d}\ \ 0]$, the innovation is $r=y_k-C\hat\xi_k^-$. A cart push may produce a speed innovation many standard deviations above prediction. For that channel $i$ only, let $s=(P_k^-)_{ii}+R_{ii}$. If $r_i^2>16s$, increase $(P_k^-)_{ii}$ by $r_i^2/4-s$. This heuristic lets a surprising speed reading correct the estimate faster. A faulty speed sensor can also trigger it.

Starting from the prediction, process independent sensor channels one at a time. For row $c_i^T$ of $C$, use the current mean $\xi$ and covariance $P$ to compute

$$
\begin{aligned}
s_i &= c_i^T P c_i + R_{ii},\qquad
K_i=P c_i/s_i,\\
\xi &\gets \xi+K_i(y_{k,i}-c_i^T\xi),\\
P &\gets (I-K_ic_i^T)P(I-K_ic_i^T)^T+R_{ii}K_i K_i^T .
\end{aligned}
$$

This scalar Joseph update avoids a dense innovation matrix inverse. Exact sensors pin the corresponding estimated coordinates to their readings. The physical parameters have bounds $\mu,\lambda\in[0.25,3]$ and $b\in[0,10]$. For a parameter coordinate $j$ outside its interval, let $\delta_j$ be the displacement to the nearest endpoint. If $P_{jj}>0$, update $\xi\gets \xi+\delta_j P e_j/P_{jj}$, with $e_j$ the corresponding basis vector. This corrects correlated components along with the parameter. The implementation takes one pass, clips any remaining parameter violations and retains the covariance. It never clips a simulated state to manufacture feasibility.

With filtering disabled, the controller uses $y_k$ directly and predicts with $\beta_0$. Changing this switch preserves the random draws for the comparison. The measured and estimated angle errors shown for a given command are computed just before that command, against the simulator state at the same time.

### What robustness means here

A completed run verifies the simulated trajectory at the integration checkpoints and after each state disturbance. The loop stops when it detects an actual state violation or cannot find a feasible replan. The fixed-command comparison can travel outside the virtual limits to show where it would have failed. A nonfinite comparison stops separately. A Gaussian distribution has unbounded support, so successful trials cannot certify feasibility under all future disturbances. Model parameters can also be difficult to distinguish when the motion does not excite the relevant modes.
