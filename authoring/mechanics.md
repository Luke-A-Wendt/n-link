One motor pushes the cart. Every hinge is passive. To raise the entire chain, the motor must supply enough work through horizontal motion, then bring the cart and every link to rest. For the nominal seven-link chain, the difference in gravitational potential energy alone is **549.36 J**. The way this energy enters the system explains why reducing both velocity and control effort is difficult.

## Coordinates and physical assumptions

![Each angle is measured from a fixed horizontal direction. In a three-link swing, the three masses rise by two, four and six link lengths.](./mechanics.svg)

Use a fixed horizontal axis pointing right and a vertical axis pointing up. The cart coordinate is $p$. Each absolute link angle $\theta_i$ increases counterclockwise from the positive horizontal. The implementation stores continuous, unwrapped angles in radians. The state consists of $d=n+1$ generalized positions and their rates,

$$
\begin{aligned}
q &= (p,\theta_1,\ldots,\theta_n) \in \mathbf{R}^d,\\
\nu &= \dot q = (v,\omega_1,\ldots,\omega_n),\\
x &= (q,\nu) \in \mathbf{R}^{2d}.
\end{aligned}
$$

The cart has index $0$, the links have indices $1,\ldots,n$, and $k$ denotes a time sample. A chain with seven links has 16 state components and one scalar input $u$. The prescribed swing starts with all angles $-\pi/2$ and ends at $+\pi/2$. Adding a whole turn leaves a given physical pose unchanged, but it changes the tracking error in these coordinates. Keeping the angles unwrapped avoids an artificial jump when passing through $\pm\pi$.

| Quantity | Nominal value | Interpretation |
|:--|:--|:--|
| $M_c$ | 1 kg | Cart mass |
| $m$ | 1 kg | Translational mass at each link tip |
| $\ell$ | 1 m | Distance between consecutive joints |
| $I$ | 1 kg m² | Additional rotary inertia of each link |
| $g$ | 9.81 m/s² | Gravitational acceleration |
| $b$ | 0 N s/m | Viscous cart drag |

All links are rigid and identical. The model assigns each tip a mass and each link a separate rotary inertia $I=m\ell^2$. This is the inertia convention of the source example. Substituting the center-of-mass inertia of a uniform slender rod would describe a different system. The joints have no actuator, spring or friction term. The finite-horizon planner uses free motion with a rail constraint. The live simulator also models taps and inelastic end stops. The rods can pass through one another. Neither mode models collisions between links.

The initial swing is planned using nominal parameters. To simulate mismatch, the physical rollout can change $m$, $\ell$ and $b$. For mass and length ratios $\mu$ and $\lambda$, the rotary inertia scales by $\mu\lambda^2$. The cart mass stays fixed.

## Geometry and the inertia matrix

Define the unit vector along a link and its counterclockwise tangent by

$$
e_i=(\cos\theta_i,\sin\theta_i),\qquad
t_i=(-\sin\theta_i,\cos\theta_i).
$$

The cart pivot lies at $r_0=(p,0)$. For tip $i$, summing rigid links eliminates the Cartesian joint constraints,

$$
\begin{aligned}
r_i &= r_0+\ell\sum_{j=1}^i e_j,\\
\dot r_i &= (v,0)+\ell\sum_{j=1}^i t_j\omega_j,\\
\ddot r_i &= (\dot v,0)+\ell\sum_{j=1}^i
(t_j\dot\omega_j-e_j\omega_j^2).
\end{aligned}
$$

The term $-\ell e_j\omega_j^2$ is the centripetal acceleration. Each earlier joint affects every tip that follows it. In particular, the number of masses moved by link $i$ is $c_i=n+1-i$, and the number moved by both $i$ and $j$ is $c_{ij}=n+1-\max(i,j)$.

With the zero of potential energy at the pivot height, the energies are

$$
\begin{aligned}
T &= \tfrac12 M_c v^2+
 \tfrac12\sum_{i=1}^n \left(m\|\dot r_i\|_2^2+I\omega_i^2\right),\\
V &= mg\sum_{i=1}^n r_{i,y}
   =mg\ell\sum_{i=1}^n c_i\sin\theta_i .
\end{aligned}
$$

Let $J_i(q)=\partial r_i/\partial q$. Its first column is $(1,0)$, its link columns are $\ell t_j$ for $j\le i$, and all later columns vanish. Collect the quadratic terms of $T$ in $\nu$,

$$
T=\tfrac12\nu^T M(q)\nu,\qquad
M(q)=\operatorname{diag}(M_c,I,\ldots,I)+m\sum_{i=1}^n J_i^T J_i .
$$

For compactness write $a_i=m\ell c_i$, $D_{ij}=m\ell^2 c_{ij}$ and $\phi_{ij}=\theta_i-\theta_j$. Since $t_i^Tt_j=\cos\phi_{ij}$, the entries are

$$
\begin{aligned}
M_{00}&=M_c+nm,\\
M_{0i}=M_{i0}&=-a_i\sin\theta_i,\\
M_{ij}&=D_{ij}\cos\phi_{ij}+I\delta_{ij},\qquad i,j\ge 1 .
\end{aligned}
$$

Here $\delta_{ij}$ is the Kronecker delta. The diagonal term in the matrix decomposition is positive definite and every $J_i^T J_i$ is positive semidefinite. Thus $M(q)\succ0$ even when all the links line up. This is what allows a Cholesky solve at every integration stage.

## Equations of motion

With $\mathcal{L}=T-V$, the Euler–Lagrange equations are

$$
\frac{d}{dt}\nabla_{\nu}\mathcal{L}-\nabla_q\mathcal{L}
=(u-bv,0,\ldots,0).
$$

One way to derive the inertial terms is to differentiate $m J_i^T\dot r_i$ for each tip. The terms $m\dot J_i^T\dot r_i$ cancel the position derivative of its kinetic energy, leaving $m J_i^T\ddot r_i$. Substituting the tip accelerations above and using $t_i^Te_j=-\sin\phi_{ij}$ yields a linear system for the instantaneous acceleration $\alpha$,

$$
M(q)\alpha=f(q,\nu,u),\qquad
\dot x=\begin{pmatrix}\nu\\ \alpha\end{pmatrix}.
$$

Its first row describes horizontal translation. Each remaining row describes rotation of one link,

$$
\begin{aligned}
f_0 &= u-bv+\sum_{j=1}^n a_j\cos\theta_j\,\omega_j^2,\\
f_i &= -g a_i\cos\theta_i
       -\sum_{j=1}^n D_{ij}\sin\phi_{ij}\,\omega_j^2,\quad i\ge1 .
\end{aligned}
$$

The browser assembles the lower triangle of $M$, factors $M=LL^T$, then solves $Ly=f$ and $L^T\alpha=y$. The acceleration depends on both the current configuration and the velocity. A constant force generally produces a changing acceleration.

### Check the one-link case

For $n=1$ the system reduces to

$$
\begin{pmatrix}
M_c+m & -m\ell\sin\theta\\
-m\ell\sin\theta & m\ell^2+I
\end{pmatrix}
\begin{pmatrix}\dot v\\ \dot\omega\end{pmatrix}
=
\begin{pmatrix}
u-bv+m\ell\cos\theta\,\omega^2\\
-mg\ell\cos\theta
\end{pmatrix}.
$$

At either vertical pose with zero rates and zero input, the right-hand side vanishes. Starting from rest at the hanging pose with the nominal parameters, a positive force gives $\dot v=2u/3$ and $\dot\omega=-u/3$ in SI units. The initial rotation is clockwise even though the desired net rotation is counterclockwise. A swing can benefit from motion away from the goal before moving toward it.

For a small perturbation $\eta$ about an equilibrium $q_\star$, the first-order dynamics simplify to

$$
M(q_\star)\ddot\eta+
\operatorname{diag}(0,-g a_1\sin\theta_{\star,1},\ldots,-g a_n\sin\theta_{\star,n})\,\eta
=(\delta u-b\dot\eta_0,0,\ldots,0).
$$

Angular stiffness has the restoring sign at the hanging pose and the destabilizing sign at the upright pose. Horizontal translation has no restoring stiffness. Consequently, an excellent open-loop trajectory can still be sensitive to small errors near the end of the swing.

## Energy, momentum and the cost of a slow swing

Two identities provide independent checks on the dynamics. The horizontal component of total momentum is the momentum conjugate to $p$. Because $\mathcal{L}$ is invariant under horizontal translation,

$$
P_x=(M_c+nm)v-\sum_{i=1}^n a_i\sin\theta_i\,\omega_i,\qquad
\dot P_x=u-bv .
$$

For total energy $E=T+V$, the Euler–Lagrange equations give

$$
\dot E=\nu^T(u-bv,0,\ldots,0)=u v-bv^2.
$$

In free motion with $b=0$, both $P_x$ and $E$ are conserved. For a constant force $u_k$ over one interval and no impulses, the exact change in energy equals $u_k(p_{k+1}-p_k)-b\int_{t_k}^{t_{k+1}}v^2\,dt$. This identity uses the force actually applied to the cart.

In an exact rest-to-rest swing, tip $i$ rises by $2i\ell$. Over a swing of duration $\tau$,

$$
\Delta E=2mg\ell\sum_{i=1}^n i=mg\ell n(n+1).
$$

The required work therefore increases quadratically with the number of identical links. The nominal values are $19.62$ J for one link, $117.72$ J for three and $549.36$ J for seven.

The controller penalizes squared force, which has a different meaning from mechanical work. Define $u_{\mathrm{rms}}^2=\tau^{-1}\int_0^\tau u^2\,dt$ and define $v_{\mathrm{rms}}$ analogously. By Cauchy–Schwarz,

$$
\frac{\Delta E}{\tau}+b\,v_{\mathrm{rms}}^2
=\frac{1}{\tau}\int_0^\tau uv\,dt
\le u_{\mathrm{rms}}\,v_{\mathrm{rms}}.
$$

For nonzero $v_{\mathrm{rms}}$ this gives a lower bound on required RMS force. With seven nominal links, a 14 s swing and $v_{\mathrm{rms}}\le 1$ m/s require $u_{\mathrm{rms}}\ge 39.24$ N. Slowing down the cart while holding duration fixed can demand **more** force. Increasing the duration relaxes this necessary bound. The bound alone cannot certify a feasible swing under the rail, slew and joint-rate limits. These statements concern exact endpoints and no external shocks.

### Why a short rail requires changing force

Suppose the cart starts and finishes at the origin, $p_0=p_N=0$. Each command $u_k$ acts for $h$ seconds. Summing actuator work by parts,

$$
\begin{aligned}
W &= \sum_{k=0}^{N-1}u_k(p_{k+1}-p_k)\\
&= -\sum_{k=1}^{N-1} p_k(u_k-u_{k-1}) .
\end{aligned}
$$

If $|p_k|\le L$ and $|u_k-u_{k-1}|\le hS$, then

$$
\Delta E\le W
\le L\sum_{k=1}^{N-1}|u_k-u_{k-1}|
\le L(N-1)h S .
$$

A constant force delivers zero net work on a round trip. With less rail travel, the total variation of force must be large enough to supply the same energy. For seven links and a rail extending 2 m to either side, the command changes must sum to at least $274.68$ N in absolute value. Smooth control distributes that variation over time. This bound uses the exact rest endpoints above and does not include any energy supplied by disturbances.

## Discrete dynamics and continuity

Let $F(x,u)=(\nu,\alpha)$ denote the continuous vector field. The controller holds $u_k$ constant over $[kh,(k+1)h)$, where $h$ is the sampling period. The resulting numerical state transition is $x_{k+1}=F_h(x_k,u_k)$. A sample can contain several integration substeps.

Using the numerical values of length and drag in SI units, the implemented substep rule is

$$
h_{\max}=\min\left(0.02\sqrt{\min(1,\ell/0.9)},\frac{0.75}{\max(1,b)}\right),\quad
s=\max(1,\lceil h/h_{\max}\rceil),\quad
\epsilon=h/s .
$$

With nominal drag, all lengths of at least 0.9 m use the same 20 ms cap. A small change in the length around 1 m therefore leaves the number of integration stages unchanged. Shorter links or high drag can require smaller substeps. For each substep starting at $z$, classical fourth-order Runge–Kutta evaluates

$$
\begin{aligned}
k_1 &= F(z,u_k),\\
k_2 &= F(z+\tfrac12\epsilon k_1,u_k),\\
k_3 &= F(z+\tfrac12\epsilon k_2,u_k),\\
k_4 &= F(z+\epsilon k_3,u_k),\\
z^+ &= z+\tfrac{\epsilon}{6}(k_1+2k_2+2k_3+k_4).
\end{aligned}
$$

The final substep supplies the next sample. At each evaluation, the implementation sets values of $\sin\theta_i$ or $\cos\theta_i$ below machine epsilon in magnitude to zero. This keeps a perfectly vertical resting chain stationary up to roundoff. Prescribing positions or snapping angles to the goal would break this recurrence. For a nominal plan the interval defect is

$$
\varepsilon_k=x_{k+1}-F_h(x_k,u_k).
$$

A small defect checks consistency with this integrator. It does not bound integration error relative to the exact continuous trajectory. A separate check can repeat each interval from the same $x_k$ with shorter substeps and compare the two endpoints.

A zero-order hold permits a force jump at sample boundaries. The bound $|u_k-u_{k-1}|\le hS$ limits its size. There is no corresponding instantaneous bound on the derivative of a stepped signal. With bounded force and no impulses, position and velocity are continuous across a switch even if acceleration changes abruptly. An applied impulse changes the generalized rates. An explicitly injected process disturbance changes the selected state components. Sensor noise changes only the reported measurement. State bounds checked on a finite grid cannot rule out excursions between checks.

## Derivatives used by the controller

For a perturbation $(\delta q,\delta\nu,\delta u)$ at any integration stage, differentiate $M\alpha=f$ to obtain

$$
M\,\delta\alpha=\delta f-(\delta M)\alpha,\qquad
\delta\dot x=(\delta\nu,\delta\alpha).
$$

The right-hand side $w=\delta f-(\delta M)\alpha$ can be evaluated directly. The cart row is

$$
\begin{aligned}
w_0 &= \delta u-b\,\delta v\\
&\quad+\sum_j a_j(\cos\theta_j\,\alpha_j-\sin\theta_j\,\omega_j^2)\,\delta\theta_j\\
&\quad+2\sum_j a_j\cos\theta_j\,\omega_j\,\delta\omega_j .
\end{aligned}
$$

For each angular row $i$, define $C_{ij}=D_{ij}(\sin\phi_{ij}\,\alpha_j-\cos\phi_{ij}\,\omega_j^2)$. The corresponding variation is

$$
\begin{aligned}
w_i &= a_i(g\sin\theta_i+\cos\theta_i\,\alpha_0)\,\delta\theta_i\\
&\quad+\sum_j C_{ij}(\delta\theta_i-\delta\theta_j)\\
&\quad-2\sum_j D_{ij}\sin\phi_{ij}\,\omega_j\,\delta\omega_j.
\end{aligned}
$$

The same Cholesky factor can solve for all perturbation columns at once. If $Z$ denotes the state derivative with respect to the concatenated initial state and held input, the stage equations integrate

$$
\dot Z=F_x Z+F_u[\,0_{1\times 2d}\;\;1\,],
\qquad
Z(0)=[\,I_{2d}\;\;0_{2d\times1}\,].
$$

Using the same Runge–Kutta stages and substep count for $x$ and $Z$ differentiates the numerical map itself. The final columns are

$$
Z(h)=[\,A_k\;\;B_k\,],\qquad
A_k=\frac{\partial F_h}{\partial x},\qquad
B_k=\frac{\partial F_h}{\partial u}.
$$

Thus the local perturbation equation is $\delta x_{k+1}=A_k\delta x_k+B_k\delta u_k$. It is exact to first order about the chosen trajectory. The [open-loop optimization](./control.html) and the [receding-horizon controller](./mpc.html) use these matrices to propose control changes and the nonlinear map to evaluate the resulting motion.

## Numerical checks and source material

The [mechanics test](../authoring/tests/plant.mjs) exercises all seven chain lengths with nominal and perturbed parameters. It reconstructs the forces from Cartesian tip accelerations, compares all columns of $A_k$ and $B_k$ with centered finite differences, and checks energy and momentum under free motion, forcing and viscous drag. Run `node authoring/tests/plant.mjs` from the extracted site directory. Its numerical thresholds are regression checks for the dynamics, separate from the tolerances used to accept a swing.

The [browser implementation](../pendulum/plant.js) eliminates the Cartesian constraints used in [the original n-link pendulum repository](https://github.com/Luke-A-Wendt/n-link/blob/main/archived/model_2.py), specifically `model_2.py`. For the general manipulator equations, see Russ Tedrake’s [Multi-Body Dynamics](https://underactuated.mit.edu/multibody.html). His [cart-pole discussion](https://underactuated.mit.edu/acrobot.html) gives useful context for underactuation. Check the angle origin and link inertias before comparing models.

