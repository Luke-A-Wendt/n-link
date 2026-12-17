This chapter describes the [finite planner](../planner.html). The [continuous controller](live.html) optimizes directly toward upright from every state, including during a fall.

A successful open-loop swing relies on entering the unstable upright configuration with almost no velocity. A small cart disturbance can change the timing of the entire swing. Model predictive control (MPC) uses the latest instruments to revise the remaining forces, applies only the first decision and repeats.

## The experiment

Run the [one-link controller](../planner.html?links=1). A solid cart follows feedback and a dashed gray cart replays the nominal forces. Both plants have the same parameter mismatch and see the same realization of physical noise. Pause after command 49, queue **Push cart**, advance one step and inspect the next force horizon. The velocity change enters at $5.0$ s. The next command can react to its measured effect.

The default sweep in time consists of a 14 s swing and a 2 s hold. There are 141 swing states, 140 nominal controls and 160 executed controls. With a known initial state, the first control comes from the optimized swing. All 159 subsequent commands require fresh optimization, including the hold. Changing the sample count changes $h=\tau/N$. The hold length rounds to the nearest control interval.

## What the controller tracks

Write $(\bar x_0,\ldots,\bar x_N,\bar u_0,\ldots,\bar u_{N-1})$ for the verified [open-loop solution](control.html). Set $\bar x_k=x_g$ for $k>N$ and $\bar u_k=0$ for $k\ge N$. The reference switches to the exact target after the terminal sample. The plant keeps moving from its own state. There is no reset at $N$.

At time $t$, let $\hat x_t$ and $\hat\beta_t$ denote the state and parameter estimates after reading the instruments. Write $x_{k|t},u_{k|t}$ for the predicted state and requested force at time $k$ based on information available at $t$. For clarity, suppress the conditioning index within one window. Define

$$
\begin{aligned}
 e_k&=x_k-\bar x_k,\qquad a_k=u_k-\bar u_k,\\
 \Delta a_k&=a_k-a_{k-1},\qquad
 a_{t-1}=u^{\mathrm{act}}_{t-1}-\bar u_{t-1}.
\end{aligned}
$$

The first difference uses actuator readback. The cost penalizes a sudden change in the **correction** to the nominal input. Physical slew limits apply to the full force.

## Full MPC problem

The horizon $1\le H\le N$ defaults to 22 intervals, or 2.2 s. The following optimization is solved approximately at each measurement, with $Q=\operatorname{diag}(16,100I_n,3I_{n+1})$, $r=0.018$, $s=0.00055$ and terminal matrix $S_{t+H}$ defined below.

$$
\begin{aligned}
\underset{x_t,\ldots,x_{t+H},\,u_t,\ldots,u_{t+H-1}}{\operatorname{minimize}}\quad
&J_t\\
\text{subject to}\quad
 &x_t=\hat x_t,\qquad u_{t-1}=u^{\mathrm{act}}_{t-1},\\
 &x_{k+1}=F_h(x_k,u_k;\hat\beta_t), &&t\le k<t+H,\\
 &|u_k|\le U,\quad |u_k-u_{k-1}|\le hs_{\max},
 &&t\le k<t+H,\\
 &|p|\le L,\quad |v|\le V,\quad
 \|\omega\|_\infty\le\Omega
 &&\text{at all predicted checkpoints}.
\end{aligned}
$$

$$
\begin{aligned}
J_t&=\frac h2\sum_{k=t}^{t+H-1}
\left(e_k^TQe_k+r a_k^2+s\left(\frac{\Delta a_k}{h}\right)^2\right)
+\frac12 e_{t+H}^T S_{t+H}e_{t+H}.
\end{aligned}
$$

Requiring the end of **every** 2.2 s window to be upright would contradict much of the swing. The moving terminal cost values tracking errors at the correct point in the planned motion. The absolute terminal box belongs to the nominal swing alone. The end-of-run 2° indicator tests every physical link for proximity to upright. It does not replace the nominal terminal tolerances or test equilibrium.

### From a shifted plan to one command

Let $(x^*_{k|t-1},u^*_{k|t-1})$ be the previous accepted window. Keep its suffix and start the rollout at $x_t^{(0)}=\hat x_t$. On the overlap, use

$$
 u_k^{(0)}=\Pi_{\mathcal U_k}
 \left(u^*_{k|t-1}+K_k\left(x_k^{(0)}-x^*_{k|t-1}\right)\right),
 \qquad x_{k+1}^{(0)}=F_h(x_k^{(0)},u_k^{(0)};\hat\beta_t).
$$

Here $\mathcal U_k$ is the interval of forces satisfying amplitude and slew relative to the preceding applied or predicted input. Append a nominal action with feedback or a terminal tracking action. If the suffix does not yield a feasible rollout, try a fresh tracking initialization with alternative feedback strengths and then a slew-limited zero request. If none pass, the simulation stops and preserves the completed prefix.

The [condensed QP](control.html#from-the-nonlinear-rollout-to-a-qp) now has $H$ free corrections. By default one SQP iteration with at most 64 inner iterations trades exact solution of a local model against the time available. The controller tests each direction by nonlinear backtracking. An accepted step must strictly reduce $J_t$ for the current measurement. The value of $J_{t+1}$ is a different optimization problem and can increase when the state changes.

The shifted trajectory supplies a warm start. Each local QP starts at zero additional increment. If the free-increment sensitivities become ill-conditioned, the implementation can recompute a local set of feedback coordinates around that forecast using the finite-window tracking recursion. It retries the QP construction once, retaining the original objective and constraints. A persistent numerical failure stops the run.

The applied command is $u_t=u^*_{t|t}$. The actual actuator and plant then produce the next observation. Keeping the best feasible solution when a correction fails preserves the current window's checked rollout. Disturbances can still make the next window infeasible.

<!-- observer -->

## Noise scales and interpretation

The same profile applies to one through seven links. The second column specifies the diffusion amplitude for each physical coordinate in its own units per $\sqrt{\mathrm{s}}$. The third specifies the sensor standard deviation in that coordinate's units per reading. Every link receives its own draw.

| Quantity | State amplitude | Sensor standard deviation |
|:---|---:|---:|
| Cart position (m) | 0.000012 | 0.000027 |
| Each absolute angle (°) | 0.000180 | 0.000600 |
| Cart speed (m/s) | 0.000270 | 0.000240 |
| Each angular rate (°/s) | 0.000900 | 0.001800 |

The force error has standard deviation **0.30 N** per held command. The simulated tip masses are scaled by $1.0001$, lengths by $1$, and the cart has drag $0.00075$ N·s/m. These fixed parameter offsets are separate from the Gaussian draws.

For example, at $h=0.10$ s the direct angular increment has standard deviation $0.00018\sqrt{0.10}\approx0.0000569$ degrees. At $h=0.05$ s that falls to $0.0000402$ degrees. In both cases the angle sensor has standard deviation $0.0006$ degrees. The nominal open-loop solve is deterministic. The finite experiment and the [live controller](live.html#independent-disturbances-in-the-live-controller) use these scales throughout execution, starting with the first noisy command.

## Measuring performance

For the controlled and fixed trials separately, compute the unwrapped error across the observed prefix of length $t+1$,

$$
 E_t=\frac{180}{\pi}\left(
 \frac{\sum_{k=0}^t\sum_{i=1}^n
 (\theta_{k,i}-\bar\theta_{k,i})^2}{(t+1)n}
 \right)^{1/2}.
$$

The live angle tile uses only the current sample. The final status gives the time-averaged RMS above. The Sensors panel instead compares measurements and estimates against simulated truth. A low estimator error and a low tracking error answer different questions.

In a [one-link test](../authoring/tests/observer.mjs), seeds 1016 through 1035 each received a +0.16 m/s push after command 50. Ipopt WASM produced 0.392–0.552° RMS tracking error across the 20 runs. Fixed commands produced 111.38–292.11°. These numbers describe one model, disturbance law and mesh. A larger impulse can leave the next tracking window infeasible.

### Repeat a disturbance study

In **Disturbance trials** the application solves one nominal trajectory and uses it for all the selected seeds. The noise factor multiplies the process, input and output standard deviations. It also changes the covariance available to the estimator. It leaves the constant plant parameters and the requested push unchanged. At factor zero there can still be parameter mismatch or a push. Select **Ideal plant** inside the settings and clear the push checkbox for an unperturbed run.

To reproduce the numerical study, choose one link and Ipopt, set the initial noise seed to 1016, choose 20 trials at 1× noise and include the push. The software adds the push after command $1+\operatorname{round}(0.35N)$. The pass count requires a complete run, no sampled limit violation and every final tilt within 2°. The JSON export includes the seed, scale, push, late count and failure reason for each trial.

### Real-time budget

The clock starts before the replan reads the sensors and ends when the updated force sequence is ready. It includes state estimation, shifting, numerical integration, QP construction, solving in the local worker and nonlinear acceptance. The first nominal command, initial solver load, subsequent physical plant integration, painting and intentional pauses are outside that per-solve measurement. A replan is late when it takes more than $1000h$ ms. The reported p95 is the sample of rank $\lceil0.95m\rceil$ among $m$ sorted replan times.

At 1× the playback scheduler targets one new action per $h$ seconds. It can slow down if a solve, repaint or browser task overruns. It never drops a control action. The rate is a simulation target, with no hard real-time guarantee. High display refresh rates, background tab throttling, graphics readback and device thermal limits all affect what the user sees. For a timing comparison, keep the same mesh, horizon, noise seed, solver tolerance and iteration limits. Use **Fastest** to remove playback pacing. A late result is still applied in simulation, so this experiment does not model a delayed actuator.

### Interpreting a stopped run

In the [finite Ipopt test](../authoring/tests/deadlines.mjs) with seed 1024, the common profile and no push, chains one through four completed the swing and hold. For five, six and seven links the controller could not construct a feasible next window at steps 101, 90 and 89 respectively. The tests retained the verified prefix. In the matched, disturbance-free comparison all seven finished. The [live experiment](live.html#how-often-does-the-chain-reach-upright) has a different goal. It keeps optimizing the same upright objective through any fall.

### Further reading and implementation

See the [replanning loop](../pendulum/feedback.js), [state and model estimator](../pendulum/estimator.js) and [trajectory linearization](../pendulum/control-model.js). [MIT Underactuated Robotics](https://underactuated.mit.edu/trajopt.html) discusses trajectory optimization, feedback and receding horizons. The [Ipopt chapter](ipopt.html) and [ADMM chapter](admm.html) explain the local solvers separately.
