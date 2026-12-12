#!/usr/bin/env python3
"""Thruster-Probe fuer Stonefish/BlueROV2: jeder Antrieb einzeln, 2 s Puls.
Misst die Antwort aus /bluerov2/odometry und ordnet Index -> dominante Achse + Vorzeichen zu.
Aufruf (in uuv-shell, Simulation laeuft):  python3 thruster_probe.py [level=0.3]"""
import sys, time, datetime, pathlib
import numpy as np

N, PRE, PULSE, POST = 8, 1.5, 2.0, 2.0
AX = ["u(vor)", "v(seit)", "w(ab)", "p(roll)", "q(nick)", "r(gier)"]


def analyse(rows):
    """rows: array [t, idx, phase(0=pre,1=pulse,2=post), u,v,w,p,q,r] -> Delta je Index (N x 6)"""
    rows = np.asarray(rows)
    out = np.full((N, 6), np.nan)
    for i in range(N):
        r = rows[rows[:, 1] == i]
        pre, pul = r[r[:, 2] == 0], r[r[:, 2] == 1]
        if len(pre) < 3 or len(pul) < 3:
            continue
        b = pre[pre[:, 0] > pre[-1, 0] - 0.5, 3:].mean(axis=0)
        e = pul[pul[:, 0] > pul[-1, 0] - 0.5, 3:].mean(axis=0)
        out[i] = e - b
    return out


def report(d):
    print(f"\n{'Idx':>3} | " + " ".join(f"{a:>8}" for a in AX) + " | dominante Achse")
    for i in range(N):
        if np.isnan(d[i]).any():
            print(f"{i:>3} | keine Daten"); continue
        lin, ang = d[i, :3], d[i, 3:]
        k = int(np.argmax(np.abs(np.r_[lin, ang * 0.2])))   # Winkel grob skaliert
        print(f"{i:>3} | " + " ".join(f"{x:8.3f}" for x in d[i]) + f" | {AX[k]} {'+' if d[i, k] > 0 else '-'}")


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray
    from nav_msgs.msg import Odometry
    level = float(sys.argv[1]) if len(sys.argv) > 1 else 0.3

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
                              tw.angular.x, tw.angular.y, tw.angular.z])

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
    print(f"Odometrie-Frames (frame_id, child_frame_id): {n.frames}, level={level}")
    for i in range(N):
        n.idx, n.phase = i, 0; run(PRE, i, 0.0)
        n.phase = 1;           run(PULSE, i, level)
        n.phase = 2;           run(POST, i, 0.0)
        print(f"Thruster {i} fertig")
    n.idx, n.phase = -1, 0
    for _ in range(10):
        n.send(-1, 0.0); rclpy.spin_once(n, timeout_sec=0.05)

    rows = np.array(n.rows)
    out = pathlib.Path.home() / "uuv_research/data" / f"thruster_probe_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(out, rows, delimiter=",", header="t,idx,phase,u,v,w,p,q,r", comments="")
    print("CSV:", out)
    report(analyse(rows[rows[:, 1] >= 0]))
    try:
        import matplotlib; matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(6, 1, figsize=(10, 9), sharex=True)
        tt = rows[:, 0] - rows[0, 0]
        for k in range(6):
            ax[k].plot(tt, rows[:, 3 + k], lw=0.8); ax[k].set_ylabel(AX[k]); ax[k].grid(alpha=.3)
            for i in range(N):
                s = rows[(rows[:, 1] == i) & (rows[:, 2] == 1)]
                if len(s): ax[k].axvspan(s[0, 0] - rows[0, 0], s[-1, 0] - rows[0, 0], alpha=.12, color=f"C{i}")
        ax[-1].set_xlabel("t [s] (Wand-Uhr); farbige Baender = Thruster-Pulse 0..7")
        fig.tight_layout(); png = out.with_suffix(".png"); fig.savefig(png, dpi=110); print("Plot:", png)
    except Exception as e:
        print("Plot uebersprungen:", e)
    n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
