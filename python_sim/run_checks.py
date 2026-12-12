import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from uuv_dynamics import Fossen6DoF, bluerov2_params

# Check 1: Energieerhaltung (ohne Daempfung/Restoring) -> Coriolis schiefsymmetrisch
p = bluerov2_params(); p['d_lin'] *= 0; p['d_quad'] *= 0; p['W'] = p['B']; p['r_g'] = np.zeros(3)
m = Fossen6DoF(p)
x0 = np.zeros(12); x0[6:] = [0.5, 0.2, -0.1, 0.3, 0.8, 0.4]
t, x = m.simulate(lambda t: np.zeros(6), 30, x0)
E = 0.5*np.einsum('ti,ij,tj->t', x[:, 6:], m.M, x[:, 6:])
print(f"[1] Energiedrift ueber 30 s: {abs(E[-1]-E[0])/E[0]:.2e}  (erwartet < 1e-6)")

m0 = Fossen6DoF()                                   # Original (leicht positiver Auftrieb)
pn = bluerov2_params(); pn['W'] = pn['B']; pn['r_g'] = np.zeros(3)
m = Fossen6DoF(pn)                                  # neutral austariert fuer Check 2
# Check 2: Surge-Sprung 20 N -> Endgeschwindigkeit analytisch
F = 20.0
t, x = m.simulate(lambda t: np.array([F, 0, 0, 0, 0, 0]), 40)
u_inf = (-m.p['d_lin'][0] + np.sqrt(m.p['d_lin'][0]**2 + 4*m.p['d_quad'][0]*F))/(2*m.p['d_quad'][0])
print(f"[2] Surge u(40 s)={x[-1,6]:.4f} m/s, analytisch u_inf={u_inf:.4f} m/s")

m = m0
# Check 3: Auftrieb (B-W = 2 N) -> freies Aufsteigen, w negativ (NED: z nach unten)
t3, x3 = m.simulate(lambda t: np.zeros(6), 40)
Fb = m.p['B']-m.p['W']; dz = m.p['d_lin'][2]; qz = m.p['d_quad'][2]
w_inf = -(-dz + np.sqrt(dz**2 + 4*qz*Fb))/(2*qz)
print(f"[3] Auftrieb w(40 s)={x3[-1,8]:.4f} m/s, analytisch w_inf={w_inf:.4f} m/s")

# Check 4: Strom 0.3 m/s in Nordrichtung, kein Schub -> Fahrzeug driftet auf nu_c zu
t4, x4 = m.simulate(lambda t: np.zeros(6), 60, nu_c_fn=lambda t: np.array([0.3, 0, 0, 0, 0, 0]))
print(f"[4] Strom: u(60 s)={x4[-1,6]:.3f} m/s (Tendenz -> 0.3)")

fig, ax = plt.subplots(1, 3, figsize=(13, 3.6))
ax[0].plot(t, x[:, 6]); ax[0].axhline(u_inf, ls='--', c='gray'); ax[0].set(title="Surge-Sprung 20 N", xlabel="t [s]", ylabel="u [m/s]")
ax[1].plot(t3, x3[:, 8]); ax[1].axhline(w_inf, ls='--', c='gray'); ax[1].set(title="Freies Aufsteigen", xlabel="t [s]", ylabel="w [m/s]")
ax[2].plot(t4, x4[:, 6]); ax[2].axhline(0.3, ls='--', c='gray'); ax[2].set(title="Strom 0.3 m/s", xlabel="t [s]", ylabel="u [m/s]")
for a in ax: a.grid(alpha=.3)
fig.tight_layout(); fig.savefig("fossen_checks.png", dpi=130)
print("Plot: fossen_checks.png")
