#!/usr/bin/env python3
"""fit_ode.py - identifiziert m, d1, d2, b je DOF aus step_identify-CSVs.

Modell:  m*dv/dt = F(t) + b - d1*v - d2*|v|*v
F(t) kommt aus thruster_state (gemessen), nicht aus einem Fit -> m und D sind absolut.
Aufruf:  python3 fit_ode.py ~/uuv_research/data/step_20261125_213223
         (Praefix ohne _odom.csv / _thrust.csv)
"""
import sys, os
import numpy as np, pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import least_squares

C45, LEVER = np.cos(np.pi / 4), 0.167
COL = {"heave": "w", "surge": "u", "sway": "v", "yaw": "r"}
REF = {  # Fossen-Referenz: m, d_lin, d_quad
    "heave": (26.07, 5.18, 36.99), "surge": (17.0, 4.03, 18.18),
    "sway": (24.2, 6.22, 21.66), "yaw": (0.28, 0.07, 1.55)}


def dof_force(F, d):
    if d == "heave": return -F[:, 4:8].sum(1)
    if d == "surge": return (F[:, 0] + F[:, 1] - F[:, 2] - F[:, 3]) * C45
    if d == "sway":  return (-F[:, 0] + F[:, 1] - F[:, 2] + F[:, 3]) * C45
    if d == "yaw":   return (-F[:, 0] + F[:, 1] + F[:, 2] - F[:, 3]) * C45 * LEVER


def simulate(p, v0, Fs, dt):
    m, d1, d2, b = p
    x, out = v0, np.empty_like(Fs)
    for k in range(len(Fs)):
        out[k] = x
        x += (Fs[k] + b - d1 * x - d2 * abs(x) * x) / m * dt
    return out


def main(prefix):
    prefix = os.path.expanduser(prefix)
    o = pd.read_csv(prefix + "_odom.csv")
    th = pd.read_csv(prefix + "_thrust.csv", header=None).values
    tt, Fi = th[:, 0], th[:, 1:9]
    dofs = [d for d in COL if (o.dof == d).any()]
    fig, ax = plt.subplots(len(dofs), 1, figsize=(9, 2.8 * len(dofs)), squeeze=False)
    ax = ax[:, 0]
    print(f"{'DOF':5s} | {'m':>7s} {'d1':>7s} {'d2':>7s} {'b[N]':>7s} {'rms':>7s} | linear: {'m':>7s} {'d':>6s} {'rms':>7s} | Ref m / d1 / d2")
    for i, d in enumerate(dofs):
        s = o[o.dof == d]
        t = s.t.values - s.t.values[0]
        v = s[COL[d]].values
        dt = np.median(np.diff(t))
        Fs = np.interp(s.t.values, tt, dof_force(Fi, d))
        if Fs[np.argmax(np.abs(Fs))] < 0: Fs = -Fs
        best = None
        for m0 in (5, 30, 150):
            sol = least_squares(lambda p: simulate(p, v[0], Fs, dt) - v, [m0, 10, 10, 0],
                                bounds=([0.05, 0, 0, -5], [1000, 500, 2000, 5]))
            if best is None or sol.cost < best.cost: best = sol
        lin = least_squares(lambda p: simulate([p[0], p[1], 0, p[2]], v[0], Fs, dt) - v,
                            [best.x[0], 10, 0], bounds=([0.05, 0, -5], [1000, 500, 5]))
        rms = lambda sol: np.sqrt(2 * sol.cost / len(v))
        m, d1, d2, b = best.x
        r = REF[d]
        print(f"{d:5s} | {m:7.2f} {d1:7.2f} {d2:7.2f} {b:+7.3f} {rms(best):7.4f} |         {lin.x[0]:7.2f} {lin.x[1]:6.2f} {rms(lin):7.4f} | {r[0]} / {r[1]} / {r[2]}")
        ax[i].plot(t, v, label="Sim (odom)")
        ax[i].plot(t, simulate(best.x, v[0], Fs, dt), "r--", label="ODE-Fit")
        ax[i].set_ylabel(d); ax[i].grid(alpha=.3)
    ax[0].legend(); ax[-1].set_xlabel("t [s]")
    out = prefix + "_odefit.png"
    fig.tight_layout(); fig.savefig(out, dpi=110)
    print("Plot:", out)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
