## Independent disturbances in the live controller

Three changes that look similar on screen have different causes. A state disturbance changes where the plant goes. Sensor noise changes what the controller observes. Actuator noise changes the force delivered to the cart. A useful test is to switch off all three, then raise only the tip-link angle **sensor** deviation. Compare the result with a disturbance of the same per-step size on the angle **state**. The first experiment changes the readout directly and can change the motion through feedback. The second directly perturbs the trajectory.

Let $d=n+1$ for $n$ links. The live observer uses the unwrapped coordinates

$$
 x=(p,\theta_1,\ldots,\theta_n,v,\omega_1,\ldots,\omega_n)
 \in\mathbf R^{2d}.
$$

Use $(b_w)_i$ for state diffusion in the units of component $i$ per square root second, $(b_y)_i$ for its sensor standard deviation per observation and $\sigma_u$ for motor standard deviation per command. With seven links there are $16+16+1=33$ editable channels. The [common profile](mpc.html#noise-scales-and-interpretation) supplies the same initial amplitudes at each length. Angles and angular rates are converted to radians and radians per second before integration.

The **Noise** switch sets all three sets of amplitudes to zero and saves their values for the current chain. Turn it on again to restore them. **Off** in the mixer does the same. Editing a muted channel activates that channel individually. The switch leaves the model parameters, manual impulses and search proposals alone. It cannot undo a force already applied or change the state diffusion fixed at the beginning of a hold.

### Which variance scales with the sample time?

Let $h=\Delta t$ be the control interval. The same amplitudes apply from $k=0$ through swing-up, balance and recovery. Changing a setting in **Config → Noise** changes that channel for future samples. Let $z_k^u$ be a standard normal scalar and $z_k^w,z_k^y$ be independent standard normal vectors with identity covariance. All draws are independent across channels and time in the probability model. For the motor, sample the error once and hold the clipped force for the whole interval,

$$
 \eta_k^u=\sigma_u z_k^u,\qquad
 a_k=\Pi_{\mathcal U_k}(u_k+\eta_k^u).
$$

The admissible interval depends on the last applied force. Near a bound, clipping gives positive probability to an endpoint. Away from clipping, the extra motor impulse has variance $h^2\sigma_u^2$. The observer reads the delivered force at the next update. Adding a second motor uncertainty term would double count that error.

Write $\mathcal I_k$ for the recorded taps, $\Phi_k$ for integration including those taps and physical rail contacts, and $D(v)=\operatorname{diag}(v)$. The plant advances under the delivered force, receives a state increment, and enforces rail contact once more through the map $\mathcal C$. Instruments then sample that physical state.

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

The force and state draws use one seeded pseudorandom stream, with a separate stream for readings. Pairs of uniform variates give $z=\sqrt{-2\log U_1}\cos(2\pi U_2)$. Each channel takes a draw even when set to zero. This lets you isolate one setting while retaining the other draws on the same chain. Changing the number of links changes how many random numbers each control interval consumes.

**Restart** begins a new trial from hanging with a fresh seed for disturbances and search proposals. Under **Config → Noise**, **Run** uses the entered seed and **New trial** generates another. The URL records the current seed, link count and solver preference. Repeating the draws does not fix graphics timing or recreate manual edits and impacts.

### Prediction through taps

Let $\beta=(\mu,\lambda,b)$ be the unknown tip mass ratio, link length ratio and cart drag coefficient. The augmented state is $\xi=(x,\beta)$. If a tap $j$ arrives $s$ seconds into a hold of length $h$, free segments compose with the velocity jump map $T_j$ as

$$
 \Phi_k=F_{h-s}\circ T_j\circ F_s.
$$

Force and parameter arguments are implicit. Multiple taps split the interval in chronological order. The observer receives the impulse vector, its point of application and time. It determines the velocity change using its own mass and length estimates. The controller never receives the simulated state as an observation shortcut.

The extended Kalman filter predicts with the map $f_k(\xi)=(\Phi_k(x,a_k,\beta;\mathcal I_k),\beta)$. It uses the analytic Runge–Kutta tangent for free motion. With taps, a forward difference of $10^{-6}$ per state coordinate differentiates the complete split map. Parameter differences have magnitude $10^{-5}$. Write

$$
 G_k=\begin{bmatrix}\partial_x\Phi_k & \partial_\beta\Phi_k \\ 0&I_3\end{bmatrix},
 \qquad
 P^- = G_k P G_k^T + \operatorname{diag}(W_k+10^{-16}I_{2d},0_{3\times3}).
$$

Initially the known start has zero state covariance and the model has mean $(1,1,0)$ with parameter standard deviations $(0.05,0.03,0.08)$. A predicted wall collision, including one in a finite-difference probe, makes the smooth derivative unreliable. For that sample the observer uses the instruments directly and reinitializes the covariance with the current sensor variances and the parameter prior variances. This changes only the estimate. The physical plant still obeys the contact law.

### Keeping the filter responsive

A long episode with nearly constant model parameters can make $P$ too small to follow an abrupt change. For observation matrix $C=[I_{2d}\;0]$ and innovation $r=y-C\hat\xi^-$, test whether any component satisfies $r_i^2>49(P^-_{ii}+R_{ii})$. If so, allow a fresh parameter displacement in the preceding interval. With $B$ the last three columns of $G_k$, use

$$
 P^-\leftarrow P^- + B\operatorname{diag}(0.10^2,0.06^2,0.16^2)B^T.
$$

For any component still exceeding that threshold, add $r_i^2/4$ to its predicted variance. These are heuristic responses to a large discrepancy. A rare sensor outlier can also trigger them.

The channels are independent conditional on the state. Assimilate them sequentially using $c_i^T$ for row $i$ of $C$. Start with the predicted mean and covariance and evaluate each row using the most recent update.

$$
\begin{aligned}
 s_i &= c_i^T P c_i+R_{ii},\qquad K_i=P c_i/s_i,\\
 \hat\xi &\leftarrow\hat\xi+K_i(y_i-c_i^T\hat\xi),\\
 P &\leftarrow (I-K_i c_i^T)P(I-K_i c_i^T)^T+R_{ii}K_iK_i^T .
\end{aligned}
$$

Corrections to parameters outside their admissible intervals propagate through the corresponding covariance column. The bounds are $[0.25,3]$ for the two ratios and $[0,10]$ for drag. A final consistency guard keeps a filtered state estimate within six current sensor deviations of its reading. A zero-deviation instrument is taken exactly. The guard does not alter the simulated state. Model parameters remain poorly identifiable when the motion offers little excitation, especially near a static equilibrium.

The [live observer](../pendulum/instruments.js) and [reproducible tests](../authoring/tests/instruments.mjs) include a change in all three physical parameters during an ongoing trial, individually edited channels, known impulses and rail impacts.
