#!/usr/bin/env python3
"""added_mass_check.py - rechnet nach, wie Stonefish 1.6.0 die Added Mass fuer Mesh-Teile
(GeometryApproxType::AUTO -> Ellipsoid) und fuer das Compound bildet.

Quelle der Formeln: Library/src/entities/SolidEntity.cpp (ComputeEllipsoidalApprox, LambKFactor)
und solids/Compound.cpp (compoundAugmentedMass).  Aufruf:
    python3 added_mass_check.py RHO mesh1.obj [mesh2.obj ...]
Beispiel:
    python3 added_mass_check.py 1031 bluerov2_phy.obj bluerov2_ring.obj
Naeherungen (nicht identisch zum C++): CG = flaechengewichteter Schwerpunkt der Dreiecke
(duenne Schale), Hauptachsen entweder = Koerperachsen oder aus der Schalen-Traegheit.
"""
import sys
import numpy as np


def load_obj(path):
    V, F = [], []
    for ln in open(path):
        p = ln.split()
        if not p:
            continue
        if p[0] == "v":
            V.append([float(p[1]), float(p[2]), float(p[3])])
        elif p[0] == "f":
            idx = [int(t.split("/")[0]) for t in p[1:]]
            idx = [i - 1 if i > 0 else len(V) + i for i in idx]
            for k in range(1, len(idx) - 1):
                F.append([idx[0], idx[k], idx[k + 1]])
    return np.array(V), np.array(F)


def shell_props(V, F):
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    cen = (a + b + c) / 3
    cg = (cen * area[:, None]).sum(0) / area.sum()
    r = cen - cg
    I = np.zeros((3, 3))
    for ai, ri in zip(area, r):
        I += ai * (ri @ ri * np.eye(3) - np.outer(ri, ri))
    return cg, I, area.sum()


def mvae(x):
    """Kumar & Yildirim, wie in Stonefish (errorTol 0.2, maxIter 10)."""
    n = len(x)
    ext = []
    for k in range(3):
        ext += [int(np.argmin(x[:, k])), int(np.argmax(x[:, k]))]
    sigma = np.zeros(n)
    for i in set(ext):
        sigma[i] = 1 / 6
    # Stonefish setzt 1/6 fuer jeden Punkt in x0 (Duplikate werden einmal gezaehlt)

    def uv():
        u = (sigma[:, None] * x * x).sum(0)
        v = (sigma[:, None] * x).sum(0)
        return u, v

    def lam():
        u, v = uv()
        return (((x - v) ** 2) / (3 * (u - v * v))).sum(1)

    L = lam()
    i_star = int(np.argmax(L))
    eps = L[i_star] - 1
    eps_tol = (1.2) ** (2 / 3) - 1
    k = 0
    while eps > eps_tol and k < 10:
        beta = eps / (4 * (1 + eps))
        sigma = (1 - beta) * sigma
        sigma[i_star] += beta
        L = lam()
        i_star = int(np.argmax(L))
        eps = L[i_star] - 1
        k += 1
    if k == 0:
        lo, hi = x.min(0), x.max(0)
        d = (hi - lo) / 2
    else:
        u, v = uv()
        d = np.sqrt(3 * (u - v * v))
    return d, k


def lamb_k(r1, r2):
    e = 1 - r2 * r2 / r1
    elog = (1 + e) / (1 - e)
    if elog > 0:
        a0 = 2 * (1 - e * e) / (e * e) * (0.5 * np.log(elog) - e)
        return a0 / (2 - a0)
    return 1.0


def added_mass(d, rho):
    r12 = (d[1] + d[2]) / 2
    ax = lamb_k(d[0], r12) * 4 / 3 * np.pi * rho * d[0] * r12 ** 2
    ay = 4 / 3 * np.pi * rho * d[2] ** 2 * d[0]
    az = 4 / 3 * np.pi * rho * d[1] ** 2 * d[0]
    return np.array([ax, ay, az])


def main():
    rho = float(sys.argv[1])
    total = {"Koerperachsen": 0.0, "Hauptachsen": 0.0}
    for path in sys.argv[2:]:
        V, F = load_obj(path)
        cg, I, S = shell_props(V, F)
        print(f"\n{path}: {len(V)} Vertices, Flaeche {S:.3f} m2, CG {np.round(cg, 3)}")
        w, R = np.linalg.eigh(I)
        variants = {"Koerperachsen": np.eye(3), "Hauptachsen": R}
        for name, Rm in variants.items():
            x = (V - cg) @ Rm
            d, k = mvae(x)
            am = added_mass(d, rho)
            total[name] += am.mean()
            print(f"  [{name}] Ellipsoid-Halbachsen {np.round(d, 3)} (Iter {k}), "
                  f"aMass x/y/z = {np.round(am, 1)} kg, Mittel {am.mean():.1f} kg")
    print("\nSumme der Mittelwerte ueber alle Teile (= Added Mass des Compounds):")
    for k, v in total.items():
        print(f"  {k}: {v:.1f} kg  -> m_total ~ {v + 11.189:.1f} kg (gemessen: 158 bis 164 kg)")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    main()
