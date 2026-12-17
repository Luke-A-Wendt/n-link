# n-link

This is a ready-to-publish static site. Extract the archive directly into your Git repository so that `index.html` and `.nojekyll` are at the repository root. Commit and push the files. In GitHub under Settings → Pages, select Deploy from a branch, the branch you pushed, and /(root).

GitHub Pages serves the files over HTTPS. No build, application server or package installation is required. Browser modules and workers need a web origin, so use the published URL for testing. The files in `authoring/` support optional rebuilding and testing. The [original simulations](archived/readme.md) and their Python scripts are historical material.

There are no CDN, analytics, API key or hosted solver dependencies. Every simulation, estimator and solver runs in this browser. The numerical notes use native MathML. GPU auto tries WebGPU and WebGL 2, whose availability and hardware acceleration depend on the environment. The default live preference is automatic. ADMM iterations run exclusively through graphics kernels. Known software renderers are rejected. While graphics are unavailable the live controller runs local nonlinear MPC without worker refinement. Ipopt is the explicit CPU choice. The Ipopt WASM files load on demand.

## Live control

Use **Noise** at the upper left to mute all state, sensor and motor noise or restore the previous levels. **Path** shows or hides the solid tip trail and dashed forecast together. **Observer** is on by default. It reconstructs cart velocity and the angular velocity of each link using positions and angles, the applied force and known pushes. Turn it off for direct velocity sensors. All three switches leave the controller running.

Open **Config → Live signals → Rates** to compare the velocity used by MPC against the simulated motion and inspect the error for the cart or a single link. The [velocity observer derivation](math.html#live-velocity-observer) explains the extended Kalman filter. On phones the view stays centered while cropping some horizontal travel at the extremes.

1. Open [Live](index.html) and let the two-link chain swing up, or choose another length from one to seven. One rolling objective drives swing-up, balance and response to disturbances. **Restart** draws a fresh seed. **Config → Set upright** starts directly at the unstable equilibrium.
2. Drag the cart, any intermediate joint or the free tip. A longer pull gives a larger impulse at release, up to 12 N·s. The cart responds horizontally. A short tap pushes right with 1.5 N·s. Focus a node with Tab and use the arrow keys to push. Hold Shift to triple the keyboard impulse. While paused, a hit changes velocity at the frozen instant.
3. **Config → Noise** provides one diffusion amplitude per state, a standard deviation per sensor reading and a motor deviation per held command. Every chain uses the same profile from the first command through recovery. Each Gaussian state increment uses the amplitude times the square root of the control period. Set position and angle diffusion to zero for continuous positions. **Plant** changes the physical mass, length and drag and lets you turn off position filtering and parameter adaptation independently of velocity estimation.
4. **Config → Solver** shows the active device, the reason for any fallback and the live horizon. Tune the iteration cap and number of free QP moves during a swing. Each sample advances 100 ms. Local trajectories span 3.6 to 5 seconds. The worker corrects a shorter sequence of upcoming moves, which can shrink under load. If a deadline expires the local nonlinear plan remains in use.
5. Open **Live values**, **Live signals** and **Controller activity** inside **Config** to inspect the simulation, tracking, estimation and solver timings. A large impulse or repeated noise may exceed the tracking limits or prevent recovery.
6. Use `?links=4&engine=auto&seed=1024` to select a specific seed. In **Noise**, **Run** repeats the draws and **New trial** samples a new seed. The same seed can still give different motion when the solver misses a deadline. The live preferences are auto, webgpu, webgl and cpu (Ipopt). GPU counters exclude the startup check.

The [continuous control notes](math.html#live) derive the live nonlinear objective, search proposals, iLQR recursion, constrained worker step, noise and timing. The live controller starts from the state estimate on every sample. The separate finite planner below is the only experiment that loads stored swing guides.

## Finite experiments in the [planner](planner.html)

1. Choose one to seven links. The initial preview shows a verified nonlinear rollout of a local reference. Play starts from the hanging state.
2. Choose the QP backend and edit the state sample count, duration, hold and look-ahead. Open **Limits, costs & noise** to change physical limits, terminal tests, penalties, estimator, perturbations and numerical budgets.
3. **Solve open loop** refines the swing. **Run live MPC** does the same and then applies the closed-loop controller. Press **Push cart** to add a velocity impulse to both trials. Pause, single-step or review any recorded command. Review is a replay of recorded data.
4. **Run trials** repeats one plan across successive noise seeds at full speed. See the [MPC notes](math.html#mpc) for the 20-seed protocol and long-chain sensitivity. Export includes the active settings, accepted plan, verification and run diagnostics as applicable.
5. Direct links can specify `?links=5&engine=gpu`. Supported engines are cpu (Ipopt), gpu (automatic), webgpu and webgl.

A solve can miss its deadline or fail to find a feasible start for a new configuration. The loop reports measured solve times, failed checks and stops. The browser is a simulation environment. Do not interpret these diagnostics as certification for use on physical equipment.

## Source and reproducibility

- `live.js` coordinates the display, command timer and pointer gestures. `pendulum/continuous.js` advances the closed loop. `pendulum/swing.js` performs the online search, Riccati sweeps and QP condensation. `contact.js` and `instruments.js` handle impacts and filtering. `solver/live-dispatch.js` manages the startup solve and backend selection.
- `pendulum/plant.js` contains RK4 dynamics and variational equations. `control-model.js` implements the initializer, nonlinear rollout, constrained SQP, warm starts and Riccati recursion.
- `pendulum/config.js` contains the active presets and path audit. `feedback.js` and `estimator.js` implement the plant experiment and augmented Kalman filter. `ensemble.js` runs seeded trials.
- `solver/` contains the QP workers, ADMM, graphics kernels and CasADi/Ipopt WebAssembly entry points. For binary sources, versions and licenses see [the runtime notice](solver/ipopt-runtime/NOTICE.txt).
- The original cart and link model is from [Luke-A-Wendt/n-link](https://github.com/Luke-A-Wendt/n-link/tree/main/archived). The included applications adapt the Optimization Atlas control code to swing-up, with new feasible guides and new controller and estimation logic. The browser application retains [GPL-3.0](LICENSE-site.md). The December 2026 update unifies the mathematical chapters, changes the interface to monochrome, and adds a constant seeded noise profile and impulses at all link nodes. Third-party runtime and font terms remain in their own directories.
- [Reference-generation instructions](authoring/guides/README.md) cover the optional offline multiple-shooting build. Changing the interactive settings does not run Python.
- Edit `authoring/always.inc` for the live page, `authoring/lab.inc` for the planner, the Markdown notes or shared template. With Pandoc, Python 3 and lxml installed, `python3 authoring/build.py` regenerates the experiments, the [MATH handbook](math.html) and redirects for the original chapter URLs. No build is required before hosting the included files.

Run the following checks at the site root with Node.js 22.7 or later. No npm packages are needed. The interface checks use a simulated DOM with real Node workers. The live and paired impulse checks use Ipopt WASM with simulated time and no wall-clock cutoff. The dispatch test uses scripted worker messages for routing checks. For graphics validation, open Live on a device with a working graphics API. Inspect the constrained startup check, the graphics kernel and the on-time GPU QP counter. The realtime check paces a two-link run for 21 seconds and adds a tip impulse after 16 seconds. Add `--cold` to delay each worker launch by 105 ms. Device performance must be measured separately in the browser.

```sh
node authoring/tests/profile.mjs 5 --observer
node authoring/tests/profile.mjs 5
node authoring/tests/velocity.mjs
node authoring/tests/console.mjs
node authoring/tests/console.mjs --slow-worker
node authoring/tests/live.mjs --all
node authoring/tests/live.mjs --all --feedback
node authoring/tests/framing.mjs
node authoring/tests/condense.mjs
node authoring/tests/swing.mjs --all --live
node authoring/tests/realtime.mjs 2
node authoring/tests/realtime.mjs 2 --feedback
node authoring/tests/dispatch.mjs
node authoring/tests/contact.mjs
node authoring/tests/instruments.mjs
node authoring/tests/mixer.mjs
node authoring/tests/scope.mjs
node authoring/tests/plant.mjs
node authoring/guides/verify.mjs
node authoring/guides/meshes.mjs
node authoring/tests/observer.mjs --all --seeds
node authoring/tests/deadlines.mjs
node authoring/tests/deadlines.mjs --kick
node authoring/tests/ipopt.mjs --all --full
node authoring/tests/interface.mjs
```
