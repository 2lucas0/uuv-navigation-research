#!/usr/bin/env python3
"""Thruster-Probe v2 (Stonefish/BlueROV2): jeder Antrieb einzeln, Puls mit normiertem Sollwert.
Loggt Twist + Tiefe (odometry), schaetzt je Antrieb die Beschleunigungsaenderung durch den Puls.
Aufruf (uuv-shell, Simulation laeuft):
  python3 thruster_probe.py [--level 0.3] [--pulse 3] [--pre 2] [--post 2] [--idx 0 1 2] [--tag name]"""
import argparse, time, datetime, pathlib
import numpy as np

N = 8
AX = ["u", "v", "w", "p", "q", "r"]
NAMES = ["FrontRight", "FrontLeft", "BackRight", "BackLeft",
         "DiveFrontRight", "DiveFrontLeft", "DiveBackRight", "DiveBackLeft"]   # erwartete Reihenfolge laut Szene
RHO, CT, D, MAXRPS = 1000.0, 0.167, 0.076, 60.0                                 # Annahme fuer Erwartungswert


def slope(t, y):
    return np.nan if len(t) < 5 else np.polyfit(t - t[0], y, 1)[0]


def analyse(rows, settle=0.5):
    """rows: [t, idx, phase(0 pre,1 puls,2 post), u,v,w,p,q,r, z] -> {idx: dict(acc[6], dv[6], z0, z1)}"""
    rows = np.asarray(rows); out = {}
    for i in range(N):
        r = rows[rows[:, 1] == i]
        pre, pul = r[r[:, 2] == 0], r[r[:, 2] == 1]
        if len(pre) < 10 or len(pul) < 10:
            continue
        pre = pre[pre[:, 0] > pre[-1, 0] - 1.5]
        p2 = pul[pul[:, 0] > pul[0, 0] + settle]
        acc = np.array([slope(p2[:, 0], p2[:, c]) - slope(pre[:, 0], pre[:, c]) for c in range(3, 9)])
        dv = pul[-5:, 3:9].mean(0) - pul[:5, 3:9].mean(0)
        out[i] = dict(acc=acc, dv=dv, z0=pul[0, 9], z1=pul[-1, 9])
    return out


def report(res, level):
    fexp = RHO * CT * (level * MAXRPS) ** 2 * D ** 4
    print(f"\nErwarteter Schub je Antrieb bei level={level}: ca. {fexp:.2f} N (Annahme Ct={CT}); "
          f"erwartete lineare Beschleunigung ca. {fexp/17*0.7:.3f}..{fexp/17:.3f} m/s^2")
    print(f"{'Idx':>3} {'Name':<15}| " + " ".join(f"a_{a:<5}" for a in AX) + "| z0->z1 [m] | lin. dominant | ang. dominant")
    for i in sorted(res):
        a, d = res[i]["acc"], res[i]
        kl, ka = int(np.nanargmax(np.abs(a[:3]))), int(np.nanargmax(np.abs(a[3:])))
        print(f"{i:>3} {NAMES[i]:<15}| " + " ".join(f"{x:7.4f}" for x in a) +
              f"| {d['z0']:.2f}->{d['z1']:.2f} | {AX[kl]}{'+' if a[kl] > 0 else '-'} {abs(a[kl]):.4f} | "
              f"{AX[3+ka]}{'+' if a[3+ka] > 0 else '-'} {abs(a[3+ka]):.4f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", type=float, default=0.3)
    ap.add_argument("--pulse", type=float, default=3.0)
    ap.add_argument("--pre", type=float, default=2.0)
    ap.add_argument("--post", type=float, default=2.0)
    ap.add_argument("--idx", type=int, nargs="*", default=list(range(N)))
    ap.add_argument("--tag", default="probe")
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray
    from nav_msgs.msg import Odometry

    class Probe(Node):
        def __init__(self):
            super().__init__('thruster_probe')
            self.pub = self.create_publisher(Float64MultiArray, '/bluerov2/setpoint/pwm', 10)
            self.sub = self.create_subscription(Odometry, '/bluerov2/odometry', self.cb, 10)
            self.idx, self.phase, self.rows, self.frames = -1, 0, [], None

        def cb(self, m):
            if self.frames is None:
                self.frames = (m.header.frame_id, m.child_frame_id)
            tw = m.twist.twist
            self.rows.append([time.time(), self.idx, self.phase, tw.linear.x, tw.linear.y, tw.linear.z,
                              tw.angular.x, tw.angular.y, tw.angular.z, m.pose.pose.position.z])

        def send(self, i, lv):
            d = [0.0] * N
            if 0 <= i < N:
                d[i] = lv
            self.pub.publish(Float64MultiArray(data=d))

    rclpy.init()
    n = Probe()

    def run(sec, i, lv):
        t_end = time.time() + sec
        while time.time() < t_end:
            n.send(i, lv)
            rclpy.spin_once(n, timeout_sec=0.05)

    t0 = time.time()
    while not n.rows and time.time() - t0 < 5:
        rclpy.spin_once(n, timeout_sec=0.1)
    if not n.rows:
        print("Keine Odometrie empfangen: laeuft die Simulation?"); return
    z_start = n.rows[-1][9]
    print(f"Frames: {n.frames}, level={a.level}, Starttiefe z={z_start:.2f} m (NED, positiv = tiefer)")
    if z_start < 1.0:
        print("WARNUNG: Fahrzeug nahe der Oberflaeche, Propeller evtl. nicht voll im Wasser -> Simulation neu starten.")
    run(2.0, -1, 0.0)
    for i in a.idx:
        n.idx, n.phase = i, 0; run(a.pre, i, 0.0)
        n.phase = 1;           run(a.pulse, i, a.level)
        n.phase = 2;           run(a.post, i, 0.0)
        print(f"Thruster {i} ({NAMES[i]}) fertig, z={n.rows[-1][9]:.2f} m")
    n.idx, n.phase = -1, 0
    for _ in range(10):
        n.send(-1, 0.0); rclpy.spin_once(n, timeout_sec=0.05)

    rows = np.array(n.rows)
    out = pathlib.Path.home() / "uuv_research/data" / f"thruster_{a.tag}_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(out, rows, delimiter=",", header="t,idx,phase,u,v,w,p,q,r,z", comments="")
    print("CSV:", out)
    report(analyse(rows[rows[:, 1] >= 0]), a.level)
    try:
        import matplotlib; matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(7, 1, figsize=(10, 11), sharex=True)
        tt = rows[:, 0] - rows[0, 0]
        for k in range(7):
            ax[k].plot(tt, rows[:, 3 + k], lw=0.8); ax[k].grid(alpha=.3)
            ax[k].set_ylabel(AX[k] if k < 6 else "z [m]")
            for i in a.idx:
                s = rows[(rows[:, 1] == i) & (rows[:, 2] == 1)]
                if len(s): ax[k].axvspan(s[0, 0] - rows[0, 0], s[-1, 0] - rows[0, 0], alpha=.12, color=f"C{i}")
        ax[-1].invert_yaxis(); ax[-1].set_xlabel("t [s]; Baender = Pulse der Thruster")
        fig.tight_layout(); png = out.with_suffix(".png"); fig.savefig(png, dpi=110); print("Plot:", png)
    except Exception as e:
        print("Plot uebersprungen:", e)
    n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
