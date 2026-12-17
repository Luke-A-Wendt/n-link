## How the swing guides were prepared

A serial pendulum can swing left or right, pump energy several times or complete extra revolutions. The resulting nonlinear program has many local solutions. A nearby trajectory gives the browser a practical starting point. The choice of path trades time and rail travel for lower force, lower cart speed and smoother commands.

### A rest-to-rest boundary value problem

We constructed one reference for each $n=1,\ldots,7$ by direct multiple shooting. Here $N=140$, $h=0.1$ s, and $d=n+1$. Let $p$ denote the cart position, $v$ its velocity and $\omega\in\mathbf R^n$ the absolute angular rates. The continuous angles $\theta_i$ are measured from the horizontal, with no wrapping at $\pm\pi$. The guide states and forces are decision variables.

$$
\begin{aligned}
\underset{x_0,\ldots,x_N,\,u_0,\ldots,u_{N-1}}{\operatorname{minimize}}\quad &J_{\mathrm{guide}}\\
\text{subject to}\quad
&x_0=(0,-\tfrac{\pi}{2}\mathbf{1}_n,0_d),\qquad
x_N=(0,\tfrac{\pi}{2}\mathbf{1}_n,0_d),\\
&x_{k+1}=F_h(x_k,u_k),\quad k=0,\ldots,N-1,\\
&|p_k|\le 1.5+0.45n,\quad |v_k|\le V_n,\quad
 \|\omega_k\|_\infty\le W_n,\quad k=0,\ldots,N,\\
&u_{N-1}=0 .
\end{aligned}
$$

The guide speed limits, in order from one through seven links, are

$$
\begin{aligned}
(V_1,\ldots,V_7)&=(2.4,2.9,3.31,3.9,4.4,5.4,5.7)\ \mathrm{m/s},\\
(W_1,\ldots,W_7)&=(4.1,5.1,6.28,6.8,7.2,8.4,8.8)\ \mathrm{rad/s}.
\end{aligned}
$$

The discrete dynamics $F_h$ apply a constant force over five 20 ms Runge–Kutta steps. For three links we additionally constrained the rates at the four interior integration points of each hold to suppress an intersample speed peak. For all chains the browser checks the denser integration grid against the active experiment limits. Rates between control nodes can exceed the guide's node limits.

### Penalizing fast motion and abrupt changes in force

Set $u_{-1}=u_N=0$ and $\Delta u_k=u_k-u_{k-1}$ for $0\le k\le N$. Write $\delta^2 u_k=\Delta u_{k+1}-\Delta u_k$. Define $\phi(z)=z^2+0.08z^4$ on dimensionless scalars. The quadratic term measures typical effort and the quartic term charges a disproportionately high cost for a brief spike. With scales $a_n=2n^{1.25}$ N, $b_n=n^{0.35}$ m and $c_n=1.25+0.18n$ m/s, the objective is

$$
\begin{aligned}
\frac{J_{\mathrm{guide}}}h
={}&\sum_{k=0}^{N-1}\left[
   \phi(u_k/a_n)+20\phi(\delta^2 u_k/a_n)
\right]+5\sum_{k=0}^{N}\phi(\Delta u_k/a_n)\\
&+\sum_{k=0}^{N}\left[
 0.15\phi(p_k/b_n)+1.4\phi(v_k/c_n)
 +\frac{1.5}{n}\sum_{i=1}^n\phi(\omega_{k,i}/1.9)
\right].
\end{aligned}
$$

The angular-rate scale is 1.9 rad/s. The difference costs use force increments on this fixed grid. The separate online slew limit constrains the increment divided by the sampling interval. A zero-order hold permits finite force changes at the sample boundaries. In the nominal model, position and velocity evolve continuously through those changes.

### Checking the result in browser arithmetic

The offline authoring pass uses CasADi and Ipopt with a separate state at every shooting node. The problem has $2d(N+1)+N$ scalar variables and $2dN$ scalar dynamics equalities. The local solution can have tiny shooting residuals that grow under unstable open-loop propagation. We therefore run a feedback-corrected nonlinear rollout once and store the resulting force sequence and states together. The maximum correction over these seven guides was below $3\times10^{-8}$ N. The browser generates its own feasible start and optimizes again under the selected limits and costs.

To compare the previous 9.9 s start with the new 14 s start, we replayed both with 100 ms holds and measured peak cart speed at 20 ms intervals. All seven new guides reduced peak cart speed, peak force, root-mean-square force and peak slew. Each used more of the rail. Peak angular rate increased for one, two and seven links. These comparisons concern nominal guide trajectories and do not predict the outcome of noisy control trials.
