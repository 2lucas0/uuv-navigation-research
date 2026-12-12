#!/usr/bin/env python3
"""Stonefish-BlueROV2: Sprungantworten fuer reine Freiheitsgrade (Heave, Surge, Sway, Gier).
Regt je Richtung mit der Antriebskombination an, die die anderen Achsen aufhebt (aus den Vorzeichen des Tests B),
passt v(t) = v_ss + (v0 - v_ss) exp(-t/tau) an und schaetzt D = F/(v_ss - v0), m_eff = tau * D.
F aus /bluerov2/thruster_state (Summe |Schub|, 45-Grad-Geometrie bzw. Hebelarm aus der Szene - Annahme).
Aufruf (uuv-shell, Simulation laeuft, Echtzeit verifiziert):
  python3 step_identify.py [--level 0.3] [--pulse 12] [--pre 3] [--post 10] [--dofs heave surge sway yaw] [--tag name]"""
import argparse, time, datetime, pathlib, sys
import numpy as np

# name: (Setpoint-Vorzeichen idx0..7, Kanal im Twist [u v w p q r], aktive Antriebe, Kraftfaktor, Einheit F, Referenz m_eff, Referenz D)
C45, LEVER = np.cos(np.pi / 4), (0.1355 + 0.1) * np.cos(np.pi / 4)
DOFS = {
    "heave": ([0, 0, 0, 0, 1, 1, 1, 1], 2, range(4, 8), 1.0, "N", 11.5 + 14.57, 5.18),
    "surge": ([-1, -1, 1, 1, 0, 0, 0, 0], 0, range(0, 4), C45, "N", 11.5 + 5.5, 4.03),
    "sway":  ([1, -1, 1, -1, 0, 0, 0, 0], 1, range(0, 4), C45, "N", 11.5 + 12.7, 6.22),
    "yaw":   ([1, -1, -1, 1, 0, 0, 0, 0], 5, range(0, 4), LEVER, "Nm", 0.16 + 0.12, 0.07),
}
N = 8


def fit_step(t, v, v0):
    from scipy.optimize import curve_fit
    f = lambda tt, vss, tau: vss + (v0 - vss) * np.exp(-tt / tau)
    try:
        p, _ = curve_fit(f, t, v, p0=[v[-1], 3.0], bounds=([-10, 0.05], [10, 300]), maxfev=4000)
        return p[0], p[1], float(np.sqrt(np.mean((f(t, *p) - v) ** 2)))
    except Exception:
        return np.nan, np.nan, np.nan


def analyse_dof(name, rows, thr):
    """rows: [t, phase, u,v,w,p,q,r, z] dieses DOF; thr: [t, T0..T7]"""
    vec, ch, act, fac, unit, mref, dref = DOFS[name]
    rows = np.asarray(rows)
    pre, pul = rows[rows[:, 1] == 0], rows[rows[:, 1] == 1]
    if len(pre) < 20 or len(pul) < 50:
        return None
    v0 = pre[pre[:, 0] > pre[-1, 0] - 1.0, 2 + ch].mean()
    tt = pul[:, 0] - pul[0, 0]
    vss, tau, rms = fit_step(tt, pul[:, 2 + ch], v0)
    F = np.nan
    thr = np.asarray(thr)
    if len(thr):
        w = thr[(thr[:, 0] >= pul[-1, 0] - 3.0) & (thr[:, 0] <= pul[-1, 0])]
        if len(w):
            F = np.abs(w[:, 1:][:, list(act)]).sum(axis=1).mean() * fac
    dv = vss - v0
    D = F / abs(dv) if np.isfinite(F) and abs(dv) > 1e-6 else np.nan
    return dict(v0=v0, vss=vss, tau=tau, rms=rms, F=F, unit=unit, D=D, m=tau * D, mref=mref, dref=dref,
                z0=pul[0, 8], z1=pul[-1, 8])


def report(res, level):
    print(f"\nlevel={level}. F aus thruster_state (Annahme: 45-Grad-Geometrie bzw. Hebelarm {LEVER:.3f} m).")
    print(f"{'DOF':<6}|  v0     v_ss    tau[s]  rms   | F        D(F/dv)   m_eff     | Fossen-Ref m / D   | m_eff/Ref  D/Ref | z0->z1")
    for n, r in res.items():
        if r is None:
            print(f"{n:<6}| keine Daten"); continue
        print(f"{n:<6}| {r['v0']:7.4f} {r['vss']:7.4f} {r['tau']:6.2f} {r['rms']:.4f} | "
              f"{r['F']:6.2f}{r['unit']} {r['D']:8.1f} {r['m']:9.1f} | {r['mref']:7.2f} / {r['dref']:5.2f}     | "
              f"{r['m']/r['mref']:8.1f} {r['D']/r['dref']:8.1f} | {r['z0']:.2f}->{r['z1']:.2f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", type=float, default=0.3)
    ap.add_argument("--pulse", type=float, default=12.0)
    ap.add_argument("--pre", type=float, default=3.0)
    ap.add_argument("--post", type=float, default=10.0)
    ap.add_argument("--dofs", nargs="*", default=["heave", "surge", "sway", "yaw"])
    ap.add_argument("--zmin", type=float, default=0.8)
    ap.add_argument("--zmax", type=float, default=5.2)
    ap.add_argument("--tag", default="step")
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray
    from nav_msgs.msg import Odometry
    try:
        from stonefish_ros2.msg import ThrusterState
    except Exception:
        ThrusterState = None

    class Node2(Node):
        def __init__(self):
            super().__init__('step_identify')
            self.pub = self.create_publisher(Float64MultiArray, '/bluerov2/setpoint/pwm', 10)
            self.create_subscription(Odometry, '/bluerov2/odometry', self.cb, 10)
            if ThrusterState:
                self.create_subscription(ThrusterState, '/bluerov2/thruster_state', self.cb_t, 10)
            self.dof, self.phase, self.rows, self.thr, self.z = "", 0, [], [], None

        def cb(self, m):
            tw = m.twist.twist
            self.z = m.pose.pose.position.z
            self.rows.append([time.time(), self.dof, self.phase, tw.linear.x, tw.linear.y, tw.linear.z,
                              tw.angular.x, tw.angular.y, tw.angular.z, self.z])

        def cb_t(self, m):
            self.thr.append([time.time()] + list(m.thrust)[:N])

        def send(self, vec, lv):
            self.pub.publish(Float64MultiArray(data=[float(x) * lv for x in vec]))

    rclpy.init()
    n = Node2()
    t0 = time.time()
    while n.z is None and time.time() - t0 < 5:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.z is None:
        print("Keine Odometrie: laeuft die Simulation?"); return
    print(f"Starttiefe z={n.z:.2f} m, level={a.level}, thruster_state: {'ja' if ThrusterState else 'NEIN (Import fehlgeschlagen)'}")

    def run(sec, vec, lv):
        t_end = time.time() + sec
        while time.time() < t_end:
            if n.z is not None and not (a.zmin < n.z < a.zmax):
                print(f"  Abbruch: Tiefe {n.z:.2f} m ausserhalb [{a.zmin}, {a.zmax}]"); return False
            n.send(vec, lv)
            rclpy.spin_once(n, timeout_sec=0.02)
        return True

    zero = [0] * N
    for name in a.dofs:
        vec = DOFS[name][0]
        n.dof, n.phase = name, 0
        run(a.pre, zero, 0.0)
        n.phase = 1
        ok = run(a.pulse, vec, a.level)
        n.phase = 2
        run(a.post, zero, 0.0)
        print(f"{name} fertig{'' if ok else ' (abgebrochen)'}, z={n.z:.2f} m")
    for _ in range(10):
        n.send(zero, 0.0); rclpy.spin_once(n, timeout_sec=0.05)

    out = pathlib.Path.home() / "uuv_research/data" / f"{a.tag}_{datetime.datetime.now():%Y%m%d_%H%M%S}"
    out.parent.mkdir(parents=True, exist_ok=True)
    res = {}
    thr = np.array(n.thr) if n.thr else np.empty((0, N + 1))
    if len(thr):
        np.savetxt(f"{out}_thrust.csv", thr, delimiter=",", comments="")
    for name in a.dofs:
        r = [[x[0], x[2]] + x[3:10] for x in n.rows if x[1] == name]
        res[name] = analyse_dof(name, r, thr) if r else None
    with open(f"{out}_odom.csv", "w") as f:
        f.write("t,dof,phase,u,v,w,p,q,r,z\n")
        for x in n.rows:
            f.write(",".join(str(v) for v in x) + "\n")
    print("CSV:", f"{out}_odom.csv", "und", f"{out}_thrust.csv")
    report(res, a.level)
    try:
        import matplotlib; matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(len(a.dofs), 1, figsize=(9, 3 * len(a.dofs)), squeeze=False)
        for k, name in enumerate(a.dofs):
            r = np.array([[x[0], x[2]] + x[3:10] for x in n.rows if x[1] == name])
            if not len(r): continue
            ch = DOFS[name][1]
            ax[k, 0].plot(r[:, 0] - r[0, 0], r[:, 2 + ch], lw=1)
            p = res.get(name)
            if p and np.isfinite(p["tau"]):
                pul = r[r[:, 1] == 1]; tp = pul[:, 0] - r[0, 0]
                ax[k, 0].plot(tp, p["vss"] + (p["v0"] - p["vss"]) * np.exp(-(pul[:, 0] - pul[0, 0]) / p["tau"]), "r--", lw=1)
            ax[k, 0].set_ylabel(f"{name} [{'rad/s' if name == 'yaw' else 'm/s'}]"); ax[k, 0].grid(alpha=.3)
        ax[-1, 0].set_xlabel("t [s]"); fig.tight_layout(); fig.savefig(f"{out}.png", dpi=110); print("Plot:", f"{out}.png")
    except Exception as e:
        print("Plot uebersprungen:", e)
    n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
