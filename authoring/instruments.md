## Independent disturbances in the live controller

Three changes that look similar on screen have different causes. A state disturbance changes where the plant goes. Sensor noise changes what the controller observes. Actuator noise changes the force delivered to the cart. A useful test is to switch off all three, then raise only the tip-link angle **sensor** deviation. Compare the result with a disturbance of the same per-step size on the angle **state**. The first experiment changes the readout directly and can change the motion through feedback. The second directly perturbs the trajectory.

Let $d=n+1$ for $n$ links. The live observer uses the unwrapped coordinates

$$
 x=(p,\theta_1,\ldots,\theta_n,v,\omega_1,\ldots,\omega_n)
 \in\mathbf R^{2d}.
$$

Use $(b_w)_i$ for state diffusion in the units of component $i$ per square root second, $(b_y)_i$ for its sensor standard deviation per observation and $\sigma_u$ for motor standard deviation per command. With seven links there are $16+16+1=33$ channels. The position-only mode disconnects eight rate sensors, leaving 25 active channels at the shared preset. The [common profile](mpc.html#noise-scales-and-interpretation) supplies the same initial amplitudes at each length. Angles and angular rates are converted to radians and radians per second before integration.

The **Noise** switch sets all three sets of amplitudes to zero and saves their values for the current chain. Turn it on again to restore them. **Off** in the mixer does the same. Editing a muted channel activates that channel individually. The switch leaves the model parameters, manual impulses and search proposals alone. It cannot undo a force already applied or change the state diffusion fixed at the beginning of a hold.

### Which variance scales with the sample time?

Let $h=\Delta t$ be the control interval. The same amplitudes apply from $k=0$ through swing-up, balance and recovery. Changing a setting in **Config → Noise** changes that channel for future samples. Let $z_k^u$ be a standard normal scalar and $z_k^w,z_k^y$ be independent standard normal vectors with identity covariance. All draws are independent across channels and time in the probability model. For the motor, sample the error once and hold the clipped force for the whole interval,

$$
 \eta_k^u=\sigma_u z_k^u,\qquad
 a_k=\Pi_{\mathcal U_k}(u_k+\eta_k^u).
$$

The admissible interval depends on the last applied force. Near a bound, clipping gives positive probability to an endpoint. Away from clipping, the extra motor impulse has variance $h^2\sigma_u^2$. The observer reads the delivered force at the next update. Adding a second motor uncertainty term would double count that error.

Write $\mathcal I_k$ for the recorded taps, $\Phi_k$ for integration including those taps and physical rail contacts, and $D(v)=\operatorname{diag}(v)$. The plant advances under the delivered force, receives a state increment, and enforces rail contact once more through the map $\mathcal C$. The full sensor model below applies with direct velocity measurements. When Observer is on, retain only the first $d$ components and their covariance block.

$$
\begin{aligned}
 w_k &= \sqrt h\,D(b_w)z_k^w,\qquad
 W_k=\operatorname{cov}(w_k)=h D(b_w)^2,\\
 x_{k+1} &= \mathcal C\big(\Phi_k(x_k,a_k,\beta_\star;\mathcal I_k)+w_k\big),\\
 y_{k+1} &= x_{k+1}+D(b_y)z_{k+1}^y,\\
 R_{k+1}&=\operatorname{cov}(y_{k+1}-x_{k+1})=D(b_y)^2.
\end{aligned}
$$

With fixed settings, $m$ independent direct increments over $T=mh$ seconds have total variance $T(b_w)_i^2$ before propagation through the dynamics. This explains the square root of $h$ on the **sample**, and $h$ on its **variance**. Dynamic coupling, feedback and contact change the resulting state covariance. The sensor and motor specifications refer to individual readings and commands. Their per-sample variance stays fixed when the clock changes. Doubling the sample rate means twice as many readings and half as long a hold.

### Repeating the experiment

The planned start $x_0$ is known exactly. The first motor command already includes $\eta_0^u$. The simulated state receives $w_0$ at the end of the first hold. The first measurement $y_1$ contains the full sensor error. The estimator uses the state diffusion settings recorded when that hold began and the sensor settings in effect at the reading. Switching to **Set upright** changes only the starting configuration. It uses the same disturbance law.

The force and state draws use one seeded pseudorandom stream, with a separate stream for readings. Pairs of uniform variates give $z=\sqrt{-2\log U_1}\cos(2\pi U_2)$. The generator advances once per channel even when set to zero or disconnected. For a disconnected velocity sensor, the draw is discarded without sampling the velocity. This lets you isolate one setting while retaining the other draws on the same chain. Changing the number of links changes how many random numbers each control interval consumes.

**Restart** begins a new trial from hanging with a fresh seed for disturbances and search proposals. Under **Config → Noise**, **Run** uses the entered seed and **New trial** generates another. The URL records the current seed, link count and solver preference. Repeating the draws does not fix graphics timing or recreate manual edits and impacts.

## Velocity observer

The [live controller](../index.html) needs a velocity for the cart and each link at every sample. Turn **Observer** on to disconnect all velocity sensors. Move the cart or push a joint and watch **Config → Live signals → Rates**. The solid line is the velocity passed to MPC and the dashed line is the simulated velocity. The second graph shows their signed difference. Use **Cart** or a link number to choose a channel. The comparison uses the same sample instant for both signals, before the next force is applied.

### What the switch changes

Group the unwrapped state into generalized coordinates $q=(p,\theta_1,\ldots,\theta_n)$ and rates $s=\dot q=(v,\omega_1,\ldots,\omega_n)$, each in $\mathbf R^d$. Each $\omega_i$ is an **absolute** angular rate in rad/s. A hinge rate relative to the preceding link would be $\omega_i-\omega_{i-1}$ for $i>1$. Cartesian joint velocities follow from [the link geometry](mechanics.html#geometry-and-the-inertia-matrix) by substituting the corresponding estimates into $\dot r_i$.

Write $\beta=(\mu,\lambda,b)$ for mass ratio, length ratio and drag, and $\xi=(q,s,\beta)$. The state dimension is $2d+3$ in both modes. Only the measurement rows change. If $H=[I_m\;0]$ selects the first $m$ coordinates, a reading and its covariance satisfy

$$
 y_k=H\xi_k+\epsilon_k,\qquad
 R_k=\operatorname{diag}((b_y)_1^2,\ldots,(b_y)_m^2).
$$

| Live switch | Measurement matrix | Readings per sample | Velocity given to MPC |
|:---|:---|:---|:---|
| **On** by default | $H_q=[I_d\;0\;0]$ | $d$ positions and angles | Posterior $\hat s_k^+$ |
| **Off** | $H_x=[I_{2d}\;0]$ | $2d$ coordinates and rates | Raw velocity packet $y_{s,k}$ |

For four links, switching the observer on reduces the packet from ten readings to five. It also knows the delivered motor force and the recorded manual impulses. The simulator supplies neither true rates nor true model parameters to the position-only update. It uses truth separately to render the motion and evaluate errors.

The **Noise** panel disables the bypassed sensor fields without erasing their settings. Velocity *process* diffusion still acts on the plant. Muting noise does not remove model mismatch. Switching **Observer** changes the measurement packet at the next sample boundary, even during swing-up. The current estimate, its covariance and the previous MPC plan carry over. Previous observations can therefore influence the prior after a switch. To start without any history of measured velocities, enable the observer before restarting.

### Why position reveals velocity

In a smooth interval with known parameters and applied force $a$, the equations of motion give

$$
 \dot q=s,\qquad \dot s=\alpha(q,s,a,\beta)=M(q,\beta)^{-1}f(q,s,a,\beta).
$$

Position at a single instant does not determine velocity. Over a short hold,

$$
 q_{k+1}=q_k+h s_k+\tfrac12 h^2\alpha_k+O(h^3),\qquad
 s_{k+1}=s_k+h\alpha_k+O(h^2).
$$

Let $A$ be the state Jacobian of the discrete flow with parameters fixed. Its upper-right block $A_{qs}=hI_d+O(h^2)$ transfers a perturbation of initial rate into the next position. The local two-sample observation matrix for the mechanical state is

$$
 \mathcal O_2=
 \begin{bmatrix} I_d & 0\\ A_{qq}& A_{qs}\end{bmatrix},
 \qquad
 \det\mathcal O_2=\det A_{qs}.
$$

It has full rank for sufficiently small positive $h$ on a smooth trajectory. This argument does not establish identifiability of all three parameters, observability through a contact, or good conditioning at every sample period. A velocity disturbance applied at the very end of a hold cannot be inferred from the simultaneous coordinate reading alone. Its effect becomes visible in later measurements.

A backward difference $(y_{q,k}-y_{q,k-1})/h$ estimates interval-average velocity. For smooth motion its deterministic error relative to the current velocity starts at $-h\alpha_k/2$. Independent sensor errors with equal covariance $R_q$ add variance $2R_q/h^2$ to the difference quotient. At $h=0.1$ s, an angular sensor deviation of $0.0006^\circ$ alone gives about $0.00849^\circ/\mathrm{s}$ of differencing noise. The implementation instead propagates the full nonlinear model and corrects its rates using position innovations.

### Prediction through taps and contacts

Let $\hat\xi_k^+$ and $P_k^+$ denote the estimate and covariance after processing sample $k$. The prediction for sample $k+1$ uses the delivered force $a_k$ and recorded events $\mathcal I_k$. If a tap $j$ arrives $\tau$ seconds into the hold, the velocity jump map $T_j$ splits the nonlinear integration,

$$
 \Phi_k=F_{h-\tau}\circ T_j\circ F_\tau,\qquad
 f_k(\xi)=\big(\Phi_k(x,a_k,\beta;\mathcal I_k),\beta\big).
$$

Multiple impulses are processed chronologically. The velocity jump uses the observer's mass and length estimates. The applied force readback already includes motor noise. Prediction uses no future readings.

Linearizing the error gives $\delta\xi_{k+1}\simeq G_k\delta\xi_k+(w_k,0)$. Independence of the new increment eliminates cross terms in its covariance. Thus

$$
\begin{aligned}
 \hat\xi_{k+1}^-&=f_k(\hat\xi_k^+),\\
 G_k&=\begin{bmatrix}\partial_x\Phi_k & \partial_\beta\Phi_k \\ 0&I_3\end{bmatrix},\\
 P_{k+1}^-&=G_kP_k^+G_k^T+
 \operatorname{diag}(hD(b_w)^2+10^{-16}I_{2d},0_{3\times3}).
\end{aligned}
$$

The small diagonal floor protects numerical pivots. The state tangent comes from the [RK4 dynamics](mechanics.html) in free motion. With impulses, the code differentiates the full split map by perturbing one initial state component by $10^{-6}$ at a time. For each enabled parameter the column uses a forward difference of $10^{-5}$, except that drag uses a backward difference when its estimate is at least $10^{-5}$. These steps are in each coordinate's numerical units.

Initialization uses the selected known rest state, zero state covariance, parameter mean $(1,1,0)$ and independent parameter standard deviations $(0.05,0.03,0.08)$. The first force includes motor noise. The first noisy observation arrives after the first hold.

### Deriving the velocity correction

Drop the time index for one measurement update. Write $r=y-H\hat\xi^-$ for the innovation and $S=HP^-H^T+R$ for its covariance. For any linear correction $\hat\xi^+=\hat\xi^-+Kr$, the posterior error is $(I-KH)\delta\xi^--K\epsilon$. The prediction and current sensor error are independent in the local model. Expanding the covariance gives

$$
 P^+(K)=P^- - KHP^- - P^-H^TK^T + KSK^T.
$$

Minimizing the trace sets $KS=P^-H^T$. Equivalently, completing the square about $K_\star=P^-H^TS^{-1}$ gives

$$
 P^+(K)=P^+(K_\star)+(K-K_\star)S(K-K_\star)^T.
$$

This minimizes the local mean-square error when $S$ is positive definite. The nonlinear dynamics, saturation, parameter bounds and covariance safeguards make the implemented extended Kalman filter an approximation.

For the position-only packet, partition $P^-$ according to $(q,s,\beta)$. The lower mechanical block of the correction is the velocity observer,

$$
 \boxed{\hat s^+=\hat s^-+
 P^-_{sq}(P^-_{qq}+R_q)^{-1}(y_q-\hat q^-)}.
$$

Even if the position and rate errors initially have zero cross covariance, free propagation couples them. For the simple constant-velocity map $q'=q+hs$, $s'=s$, the new cross block is $P^-_{sq}=P^+_{sq}+hP^+_{ss}$ before any correlated process terms. For the actual chain, $G_k$ includes coupling between different links. A residual at one angle can correct several velocities at once.

### Numerical implementation

The measurement covariance is diagonal. The code processes one scalar channel at a time. For row $c_i^T$ of $H$ use the latest mean and covariance, so each innovation accounts for earlier rows. This is equivalent to the batch correction for a fixed linear measurement model with independent errors.

$$
\begin{aligned}
 \rho_i&=c_i^TPc_i+R_{ii},\qquad K_i=Pc_i/\rho_i,\\
 \hat\xi&\leftarrow\hat\xi+K_i(y_i-c_i^T\hat\xi),\\
 P&\leftarrow (I-K_i c_i^T)P(I-K_i c_i^T)^T+R_{ii}K_iK_i^T .
\end{aligned}
$$

The last line is the Joseph covariance update. Each row selects a single coordinate, so $Pc_i$ is a column of $P$. The updated pivot column equals $R_{ii}K_i$. The implementation maintains symmetry, floors negative diagonal roundoff at zero and needs no dense innovation inverse. Only the first $d$ rows are processed when Observer is on.

### Adaptation and safeguards

- **Model changes.** Before the scalar pass, test each available residual against $r_i^2>49(P^-_{ii}+R_{ii})$. A large discrepancy with adaptation enabled admits a parameter jump in the preceding hold. For the last three columns $B$ of $G_k$ add $B\operatorname{diag}(0.10^2,0.06^2,0.16^2)B^T$ to $P^-$. For any observed component still above the threshold, increase its diagonal variance by $r_i^2/4$. These are heuristics. A sensor outlier can also trigger them.
- **Bounds.** The two ratios are limited to $[0.25,3]$ and drag to $[0,10]$. If parameter $j$ needs a change $\Delta_j$ to reach its bound and $P_{jj}>10^{-30}$, shift the mean by $\Delta_jP_{:j}/P_{jj}$ before final clipping. Observed states are restricted to six current sensor deviations around the reading. A zero-variance reading is used exactly. Unobserved rates are never clamped against a sensor value.
- **Rail stops.** A predicted impact, including one in a derivative probe, invalidates the smooth tangent. The filter reanchors available coordinates to the measurements and restores the parameter prior variances. In observer mode it keeps the predicted post-impact rates. For each hidden rate $s_i$, reset its variance to $0.05^2+2(R_q)_{ii}/h^2+h(b_w)_{d+i}^2+10^{-16}$ in squared SI units. This conservative reset uses the differencing scale only for uncertainty. Cross covariances restart at zero. A failed numerical update follows the same rule, retaining the previous estimate for any nonfinite predicted rate. The simulated trajectory is untouched.
- **Optional adaptation.** Under **Config → Plant**, clearing **Filter positions and adapt the model** fixes $\beta=(1,1,0)$ and passes raw positions to MPC. With Observer on the fixed-model filter still reconstructs rates. Its parameter sensitivities and uncertainty are zeroed before propagation. With both controls off the whole state packet passes directly to MPC. Re-enabling adaptation restores the parameter prior. A full-state filter resuming from raw measurements first anchors to one packet.

### From instruments to the controller

At each control boundary the [live loop](../pendulum/continuous.js) forms a packet of exactly $d$ or $2d$ readings. The [observer](../pendulum/instruments.js) predicts using the previous hold's diffusion settings and corrects with the current sensor settings. Let $\tilde q$ denote filtered coordinates when adaptation is enabled, or $y_q$ otherwise. The initial point for the next nonlinear optimization is

$$
 z_0=\begin{cases}
 (\tilde q,\hat s^+)&\text{Observer on},\\
 (\tilde q,y_s)&\text{Observer off}.
 \end{cases}
$$

With direct sensors and adaptation enabled, the filter can use rate readings internally to refine position and parameter estimates. The rates sent to MPC are still the raw readings. The [Rates plots](../pendulum/scope.js) evaluate $e_s=(z_0)_s-s_{\mathrm{true}}$ for diagnostics only. The [regression test](../authoring/tests/velocity.mjs) injects a hidden velocity error, reconstructs known impulses, exercises a rail collision and changes the velocity sensor deviations under identical seeds. In observer mode the forecast must remain identical under that last change.
