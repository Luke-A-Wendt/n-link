## Impulses at the cart and link nodes {#cart-and-tip-impulses}

A drag applies a single **impulse** $j=\int F(t)\,dt$ in newton seconds when released. Positive $j_x$ points right and positive $j_y$ points up. The motor continues applying its commanded force $u$ in newtons until the next control decision.

Number the points from the cart pivot $r_0$ through the intermediate joints $r_1,\ldots,r_{n-1}$ to the free tip $r_n$. Suppose the selected point is $r_s$ and write $J_s=\partial r_s/\partial q$. The virtual work identity $j^T\delta r_s=j^T J_s\delta q$ gives the generalized impulse $g_s=J_s^T j$. The geometry above gives every component explicitly,

$$
 (g_s)_0=j_x,\qquad
 (g_s)_i=
 \begin{cases}
 \ell(-j_x\sin\theta_i+j_y\cos\theta_i), & 1\le i\le s,\\
 0, & s<i\le n .
 \end{cases}
$$

The rail absorbs a vertical impulse applied to the cart. At an intermediate joint, the point of application depends only on the cart and the preceding links up to that joint. Consequently, the angular components of $g_s$ beyond $s$ vanish. The tip allows all $n$ angular components to contribute.

Integrating the equations of motion across the event leaves positions continuous and gives the momentum jump

$$
 q^+=q^-,\qquad
 M(q)(\nu^+-\nu^-)=g_s .
$$

The implementation solves the full linear system with a Cholesky factorization. Coupling in $M$ means that even links beyond the selected point can change velocity. For example, start two nominal links upright and at rest. A horizontal impulse of $+1$ N·s at their common joint gives the following system in SI units,

$$
 \begin{pmatrix}3&-2&-1\\-2&3&1\\-1&1&2\end{pmatrix}
 \begin{pmatrix}v^+\\\omega_1^+\\\omega_2^+\end{pmatrix}
 =
 \begin{pmatrix}1\\-1\\0\end{pmatrix},
 \qquad
 \begin{pmatrix}v^+\\\omega_1^+\\\omega_2^+\end{pmatrix}
 =
 \tfrac14\begin{pmatrix}1\\-1\\1\end{pmatrix}.
$$

The two links initially turn in **opposite directions**. The same horizontal impulse at the free tip instead gives $(v^+,\omega_1^+,\omega_2^+)=(1,-1,-3)/8$. With a single nominal upright link at rest, a $+1$ N·s horizontal cart impulse produces $v^+=2/3$ m/s and $\omega^+=1/3$ rad/s. Moving the application point to its tip gives $v^+=1/3$ m/s and $\omega^+=-1/3$ rad/s.

Away from simultaneous rail impacts, the horizontal momentum jump equals $j_x$. Since the potential is unchanged, the energy jump is the impulse dotted with the average Cartesian velocity of the selected point,

$$
 E^+-E^-=\tfrac12 j^T J_s(\nu^++\nu^-).
$$

A pull opposing the motion can therefore remove energy.

## Inelastic rail stops

The live cart center obeys $-L\le p\le L$. The following contact rule supplements the live plant. The nominal planner still requires a feasible path without relying on impact forces.

Write $e_0=(1,0,\ldots,0)^T$, $r=M^{-1}e_0$ and $\kappa=e_0^Tr>0$. At the stop $p=\sigma L$ with $\sigma\in\{-1,1\}$ and outward velocity $\sigma v^->0$, an inelastic collision cancels the cart velocity through a horizontal reaction impulse $j_{\mathrm{wall}}$. In scalar form,

$$
 j_{\mathrm{wall}}=-\frac{v^-}{\kappa},\qquad
 \nu^+=\nu^-+r j_{\mathrm{wall}},\qquad
 E^+-E^-=-\frac{(v^-)^2}{2\kappa}.
$$

All angular coordinates remain continuous. Angular rates generally change. Simply setting $v$ to zero would omit the momentum transfer to the chain.

At rest against the stop, compute the free acceleration $\alpha=M^{-1}f$. If $\sigma\alpha_0>0$, the required horizontal reaction $F_c=-\alpha_0/\kappa$ keeps the cart fixed while the links evolve under $\alpha+rF_c$. The stop cannot pull the cart. When the acceleration turns inward, the cart returns to free motion.

The [contact integrator](../pendulum/contact.js) checks each RK4 substep. A cubic Hermite interpolant of the cart position identifies possible excursions that reverse before a substep ends. A new integration verifies each candidate. The code bisects a bracketed crossing or release, resolves the event and integrates the remaining fraction of the substep. This numerical detection has finite temporal resolution. A position perturbed outside the rail by an external state change is brought back to the nearest stop before integration. An estimate outside the rail receives the same treatment in its own prediction, leaving the actual trajectory untouched.

The [impulse and contact tests](../authoring/tests/contact.mjs) verify momentum and work at every node, the observer prediction through multiple impulses, impact energy loss, free flight and sustained contact across all seven chain sizes.
