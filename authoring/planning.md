The [trajectory planner](../planner.html?links=3) asks what forces can achieve one complete swing. It also runs a finite tracking experiment against the resulting plan. The [live controller](../index.html?links=3) uses the same mechanics and keeps acting after the swing. Comparing them requires separating three quantities that are easy to confuse.

## Duration, samples and look-ahead

Let $S$ count the sampled states, including both endpoints, and let $\tau$ be the swing duration. A command applies between consecutive samples. A prediction window spans $H$ of those intervals. Then

$$
 N=S-1,\qquad h=\frac{\tau}{N},\qquad
 t_k=kh,\qquad T_{\mathrm{look}}=Hh.
$$

The state dimension is $2(n+1)$, with one position and one rate for the cart and each link. The open-loop plan needs $N$ scalar forces. A local update of a moving window needs only $H$ scalar corrections after the dynamics have been eliminated. The controller has roughly $h$ seconds between commands to calculate an update.

For three links and 141 samples over 14 seconds, there are eight state components and 140 forces. The sample period is 100 ms. A 22-step prediction covers 2.2 seconds. Change **Samples** to 281 with the same duration. The solver now has 50 ms per command and sees just 1.1 seconds ahead. Restoring a 2.2-second prediction requires 44 steps.

<!-- grid -->

## Energy and time resolution

An exact rest-to-rest swing without external taps and with nominal masses requires the potential energy increase derived in the [work balance](mechanics.html#energy-momentum-and-the-cost-of-a-slow-swing). For the nominal drag-free model, the mean rate of mechanical work is

$$
 \overline P=\frac{mg\ell n(n+1)}{\tau}.
$$

Doubling the number of time intervals changes neither this work nor its mean rate at fixed duration. Doubling the duration halves the mean rate. The formula only accounts for the net mechanical work delivered to the ideal system. Actuator losses, braking and friction can raise the energy drawn from a real supply.

## Reading a planned swing

1. Select **Solve open loop** to refine the nominal force sequence. Check the terminal errors and the peak speeds before interpreting the cost. The open-loop problem below defines what must pass.
2. Select **Run live MPC** in the planner to run the finite experiment with the same settings. The displayed hold extends the experiment beyond the swing. For a requested hold of $T_{\mathrm{hold}}$, the planner appends $\operatorname{round}(T_{\mathrm{hold}}/h)$ commands. At the default 100 ms interval a two-second hold adds 20 commands.
3. Compare the measured motion with the forecast after a disturbance. The forecast starts from an estimate of the state. At the following measurement the controller updates that estimate and can change the rest of the force sequence.

In the mechanics chapter, $p$ and $v$ denote cart position and velocity. The solver chapters use local notation in which $p$ counts optimization variables and $v$ is a vector of force corrections. The state dimension depends on link count, while the number of free corrections depends on the time grid.
