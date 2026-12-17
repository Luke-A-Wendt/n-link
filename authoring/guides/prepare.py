"""Rebuild the seven nominal swing-up guides from the saved NLP warm starts."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
import casadi as ca
import numpy as np

HERE = Path(__file__).resolve().parent
N, DT = 140, 0.1
VMAX = (0, 2.4, 2.9, 3.31, 3.9, 4.4, 5.4, 5.7)
WMAX = (0, 4.1, 5.1, 6.28, 6.8, 7.2, 8.4, 8.8)


def integrate(n, substeps):
    """One or more 20 ms RK4 steps with a held force."""
    d = n + 1
    x = ca.SX.sym("x", 2*d)
    u = ca.SX.sym("u")
    theta, omega = x[1:d], x[d+1:]
    count = np.arange(n, 0, -1)
    r = ca.DM(count)
    R = ca.DM(np.minimum.outer(count, count))
    s, c = ca.sin(theta), ca.cos(theta)
    M = ca.SX.zeros(d, d)
    b = ca.SX.zeros(d)
    M[0, 0] = d
    M[0, 1:] = (-r*s).T
    M[1:, 0] = -r*s
    M[1:, 1:] = ca.DM.eye(n) + R*(c@c.T + s@s.T)
    b[0] = u + ca.dot(r*c, omega*omega)
    b[1:] = -9.81*r*c - (R*(s@c.T - c@s.T))@(omega*omega)
    # CasADi gives the upper triangular factor, M = H^T H.
    H = ca.chol(M)
    acceleration = ca.solve(H, ca.solve(H.T, b))
    f = ca.Function("rhs", [x, u], [ca.vertcat(x[d:], acceleration)])
    z, h = x, DT/5
    for _ in range(substeps):
        k1 = f(z, u)
        k2 = f(z+h/2*k1, u)
        k3 = f(z+h/2*k2, u)
        k4 = f(z+h*k3, u)
        z = z+h/6*(k1+2*k2+2*k3+k4)
    return ca.Function("step", [x, u], [z])


def phi(z):
    return ca.sumsqr(z) + 0.08*ca.sumsqr(z*z)


def solve(n, seed):
    """Exact endpoint constraints and fixed-step multiple shooting in Ipopt."""
    d = n+1
    size = 2*d
    x = ca.MX.sym("x", size, N+1)
    u = ca.MX.sym("u", 1, N)
    sx, su = np.asarray(seed["states"]), np.asarray(seed["force"])
    if sx.shape != (N+1, size) or su.shape != (N,):
        raise ValueError("Incorrect warm-start dimensions")

    scale = 2*n**1.25
    du = ca.horzcat(u[0], u[1:]-u[:-1], -u[-1])
    cost = DT*(phi(u/scale) + 5*phi(du/scale) + 0.15*phi(x[0, :]/n**0.35)
               + 1.4*phi(x[d, :]/(1.25+0.18*n)) + 1.5*phi(x[d+1:, :]/1.9)/n
               + 20*phi((du[1:]-du[:-1])/scale))

    bound = np.full(sx.shape, np.inf)
    bound[:, 0] = 1.5 + 0.45*n
    bound[:, d] = VMAX[n]
    bound[:, d+1:] = WMAX[n]
    high = np.r_[bound.flatten(), np.full(N, np.inf)]
    low = -high
    target = np.r_[0, np.full(n, np.pi/2), np.zeros(d)]
    low[:size] = high[:size] = -target
    low[N*size:(N+1)*size] = high[N*size:(N+1)*size] = target
    low[-1] = high[-1] = 0

    # The three-link branch needs extra rate limits inside each hold.
    if n == 3:
        step = integrate(n, 1).map(N)
        y = x[:, :-1]
        mid = []
        for j in range(5):
            y = step(y, u)
            if j < 4:
                mid.append(y[d:, :])
        g = ca.vec(ca.horzcat(x[:, 1:]-y, ca.vertcat(*mid[:2]), ca.vertcat(*mid[2:])))
        gb = np.r_[np.zeros(size*N), np.tile(bound[1, d:], N*4)]
    else:
        y = integrate(n, 5).map(N)(x[:, :-1], u)
        g = ca.vec(x[:, 1:]-y)
        gb = np.zeros(size*N)
    problem = {"x": ca.vertcat(ca.vec(x), u.T), "f": cost, "g": g}
    opts = {"print_time": False, "ipopt": {
        "print_level": 0, "sb": "yes", "mu_strategy": "adaptive", "max_iter": 100,
        "tol": 1e-11, "acceptable_tol": 1e-10, "bound_relax_factor": 0.0}}
    solver = ca.nlpsol("guide", "ipopt", problem, opts)
    result = solver(x0=np.r_[sx.flatten(), su], lbx=low, ubx=high, lbg=-gb, ubg=gb)
    z = result["x"].full().ravel()
    stats = solver.stats()
    error = max(float(np.max(abs(result["g"].full().ravel())-gb)),
                float(np.max(low-z)), float(np.max(z-high)))
    if not stats["success"] or not error < 1e-9:
        raise ArithmeticError((n, stats["return_status"], error))
    print(f"{n} links   {stats['return_status']}   J = {float(result['f']):.8f}"
          f"   max violation = {error:.3g}", flush=True)
    return {"states": z[:-N].reshape(-1, size).tolist(), "force": z[-N:].tolist(),
            "time": [round(k*DT, 1) for k in range(N+1)]}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=HERE.parents[1]/"pendulum"/"guides")
    p.add_argument("links", nargs="*", type=int, help="one or more integers from 1 to 7")
    args = p.parse_args()
    warm = json.loads((HERE/"starts.json").read_text())
    args.output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as work:
        for n in args.links or range(1, 8):
            source = Path(work)/f"{n}.json"
            source.write_text(json.dumps(solve(n, warm[str(n)]), allow_nan=False))
            subprocess.run(["node", HERE/"project.mjs", source, args.output/source.name],
                           check=True)


if __name__ == "__main__":
    main()
