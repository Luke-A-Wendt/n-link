# Original simulations

This archive contains the Python models, generated equations, notes, reference papers and animations from the original project. The [original README](original-readme.md.txt) is preserved as plain text. The plots show cart position, link angles, and applied force over time. Select a link count to open the Python script that produced the corresponding simulation.

| Links | Trajectory | Swing-up |
| ---: | --- | --- |
| [1](1/sim.py) | ![Single-link trajectory](1/sim.png) | ![Single-link swing-up](1/sim.gif) |
| [2](2/sim.py) | ![Two-link trajectory](2/sim.png) | ![Two-link swing-up](2/sim.gif) |
| [3](3/sim.py) | ![Three-link trajectory](3/sim.png) | ![Three-link swing-up](3/sim.gif) |
| [4](4/sim.py) | ![Four-link trajectory](4/sim.png) | ![Four-link swing-up](4/sim.gif) |
| [5](5/sim.py) | ![Five-link trajectory](5/sim.png) | ![Five-link swing-up](5/sim.gif) |
| [6](6.2/sim.py) | ![Six-link trajectory](6.2/sim.png) | ![Six-link swing-up](6.2/sim.gif) |
| [7](7.2/sim.py) | ![Seven-link trajectory](7.2/sim.png) | ![Seven-link swing-up](7.2/sim.gif) |

### Simulation files

The directory names retain the original numbering. The [loops](loops/) pair the upward and downward motions.

| Links | Earlier versions | Swing-up with position constraints | Swing-down | Loop |
| ---: | --- | --- | --- | --- |
| 1 | [1](1/) | [1.2](1.2/) | [1.2.down](1.2.down/) | [GIF](loops/1.gif) |
| 2 | [2](2/) | [2.2](2.2/) | [2.2.down](2.2.down/) | [GIF](loops/2.gif) |
| 3 | [3](3/) | [3.2](3.2/) | [3.2.down](3.2.down/) | [GIF](loops/3.gif) |
| 4 | [4](4/) | [4.2](4.2/) | [4.2.down](4.2.down/) | [GIF](loops/4.gif) |
| 5 | [5](5/), [5.1](5.1/) | [5.2](5.2/) | [5.2.down](5.2.down/) | [GIF](loops/5.gif) |
| 6 | [6.1](6.1/) | [6.2](6.2/), [6.3 with slack variables](6.3/) | [6.2.down](6.2.down/) | [GIF](loops/6.gif) |
| 7 | — | [7.2](7.2/) | — | — |

## Original n-link model derivation

The three SymPy scripts trace the development of the model.

1. [model_0.py](model_0.py) uses relative joint angles.
2. [model_1.py](model_1.py) uses absolute link angles to simplify the trigonometric expressions.
3. [model_2.py](model_2.py) adds Cartesian coordinates and enforces the link geometry with Lagrange multipliers.

![Handwritten derivation of the n-link model](.readme/notes/16455457269533866.png)

![Derivation using Lagrange multipliers](.readme/notes/16455488256137190.png)

**Initialization.** In the original experiments, both formulations converged much faster with a good initial guess. The Lagrange multiplier formulation also let us initialize $x$ and $y$ alongside $\theta$, which appeared to speed up convergence.

![Notes on the infinite-link limit](.readme/notes/16455477895441790.png)

The [notebook pages](.readme/notes/) also include the [single-link](.readme/notes/16456760452015686.png) and [two-link](.readme/notes/16456756380526398.png) equations.

## References

| System | Paper | Demonstration |
| --- | --- | --- |
| Single pendulum | [PDF](single_pendulum.pdf) | [Video](https://youtu.be/kO8XzqTLU9Q) |
| Triple pendulum | [PDF](triple_pendulum.pdf) | [Video](https://youtu.be/cyN-CRNrb3E) |

The original code uses the [MIT License](../LICENSE). Referenced papers retain their authors’ terms.
