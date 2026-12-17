# Nominal swing-up trajectories

The seven reference guides are in `pendulum/guides/` at the site root. Each stores 141 states and 140 piecewise-constant cart forces, all in SI units. Angles are absolute, unwrapped and measured counterclockwise from the horizontal. The state order is cart position, all angles, cart velocity and all angular velocities. See [the offline problem](method.md) for the equations, scales and construction. These tools are for authors. The interactive experiment runs locally in JavaScript and WebAssembly.

## Verify the stored files

From the extracted site root, run

```sh
node authoring/guides/verify.mjs
```

The check recomputes every hold from its stored start, inspects all 20 ms Runge–Kutta substeps and separately replays the forces from the hanging state without resets. It checks the endpoint against the upright state, control and rate limits, the state layout and duplicated pose fields. A zero per-step defect means that this integrator reproduced each next sample in this runtime. It does not bound the error against exact continuous dynamics.

[comparison.csv](comparison.csv) includes the prior Optimization Atlas v13 preset for each link count. To repeat that comparison, pass its extracted static root as a second path.

```sh
node authoring/guides/verify.mjs /path/to/atlas-v13
```

The previous and new paths use 99 and 140 holds respectively. Both start with the same physical plant at rest. The previous paths are the result of calling the previous site's `seedPlan` with its original `swingPreset`. The new paths are the projected guide files before further browser optimization. The CSV reports maximum absolute cart travel, maximum absolute cart speed and largest absolute angular rate over all 20 ms substeps. Force statistics use the 100 ms commands, with zero preceding the first command. The angle increment is the largest absolute change in any unwrapped angle per 100 ms. Defect and terminal columns report the maximum absolute component error across the state, in its respective SI units. The final column comes from uninterrupted replay. Changes in floating-point implementations can amplify under open-loop propagation, especially near the upright equilibrium.

Run `node authoring/guides/meshes.mjs` to check the browser initializer and the independent nonlinear audit at 71, 101, 121, 140, 141, 142, 161, 181, 211 and 281 state samples for each chain. This checks starting feasibility only. Closed-loop robustness also depends on the estimator, plant, disturbances and timing.

## Regenerate the guides

The tested authoring environment used Python 3.12, CasADi 3.8.2 with Ipopt, NumPy 2.3.5 and Node 24.24. The original swing-up branch was explored using a combination of the earlier feasible starts, longer horizons, lower-order shooting grids and lifting shorter chains to a larger number of links. `starts.json` contains the actual numerical starting points of the final optimization passes. These are intermediate iterates, some infeasible, included to make local branch selection reproducible. None are loaded by the site.

```sh
python3 authoring/guides/prepare.py --output /tmp/guide-check
```

Use an optional list of link counts after the output argument to rebuild a subset. Omitting `--output` writes the new trajectories directly to `pendulum/guides/`. The Python model reconstructs the inertia matrix, Cholesky solve and RK4 dynamics. The final solve uses CasADi differentiation and Ipopt with exact Hessians and zero bound relaxation. The script rejects unsuccessful solves or constraint errors above 10⁻⁹. It then invokes `project.mjs` to compensate for accumulated floating-point differences through the tracking feedback, resimulate every hold with the shipped plant and check the next initialization. Across the reference builds the largest force correction was 2.70 × 10⁻⁸ N, the largest absolute endpoint component was 4.48 × 10⁻¹⁰, and the largest one-step defect in the same JavaScript runtime was zero. Different numerical libraries can change the final digits or the local minimum.
