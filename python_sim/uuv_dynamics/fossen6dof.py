"""Fossen 6-DoF Referenzmodell (ohne ROS).
M nu_dot + C(nu) nu + D(nu) nu + g(eta) = tau,  eta_dot = J(eta) nu
eta=[x,y,z,phi,theta,psi] (NED), nu=[u,v,w,p,q,r] (body). Wasserstroemung: nu_r = nu - nu_c.
Parameter: ungefaehre Literaturwerte (BlueROV2, von Benzon et al. 2022) -> spaeter identifizieren!
"""
import numpy as np
from scipy.integrate import solve_ivp


def S(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def Rzyx(phi, th, psi):
    cf, sf, ct, st, cp, sp = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th), np.cos(psi), np.sin(psi)
    return np.array([[cp*ct, -sp*cf + cp*st*sf, sp*sf + cp*cf*st],
                     [sp*ct, cp*cf + sf*st*sp, -cp*sf + st*sp*cf],
                     [-st, ct*sf, ct*cf]])


def Tzyx(phi, th):
    cf, sf, ct, tt = np.cos(phi), np.sin(phi), np.cos(th), np.tan(th)
    return np.array([[1, sf*tt, cf*tt], [0, cf, -sf], [0, sf/ct, cf/ct]])


def bluerov2_params():
    return dict(
        m=11.5, W=112.8, B=114.8,
        r_g=np.array([0, 0, 0.02]), r_b=np.array([0, 0, 0.0]),
        I=np.diag([0.16, 0.16, 0.16]),
        added=np.array([5.5, 12.7, 14.57, 0.12, 0.12, 0.12]),      # -X_udot, -Y_vdot, ...
        d_lin=np.array([4.03, 6.22, 5.18, 0.07, 0.07, 0.07]),
        d_quad=np.array([18.18, 21.66, 36.99, 1.55, 1.55, 1.55]),
    )


class Fossen6DoF:
    def __init__(self, p=None):
        p = p or bluerov2_params()
        self.p = p
        MRB = np.zeros((6, 6))
        MRB[:3, :3] = p['m']*np.eye(3)
        MRB[:3, 3:] = -p['m']*S(p['r_g'])
        MRB[3:, :3] = p['m']*S(p['r_g'])
        MRB[3:, 3:] = p['I']
        self.MA = np.diag(p['added'])
        self.M = MRB + self.MA
        self.Minv = np.linalg.inv(self.M)
        self.Dl = np.diag(p['d_lin'])
        self.Dq = p['d_quad']

    def coriolis_force(self, nu_r):
        a = self.M @ nu_r                    # C(nu)nu fuer Gesamtmasse (schiefsymmetrisch)
        a1, a2 = a[:3], a[3:]
        C = np.zeros((6, 6))
        C[:3, 3:] = -S(a1)
        C[3:, :3] = -S(a1)
        C[3:, 3:] = -S(a2)
        return C @ nu_r

    def g(self, eta):
        W, B, rg, rb = self.p['W'], self.p['B'], self.p['r_g'], self.p['r_b']
        f, t = eta[3], eta[4]
        sf, cf, st, ct = np.sin(f), np.cos(f), np.sin(t), np.cos(t)
        xg, yg, zg = rg; xb, yb, zb = rb
        return np.array([
            (W-B)*st, -(W-B)*ct*sf, -(W-B)*ct*cf,
            -(yg*W - yb*B)*ct*cf + (zg*W - zb*B)*ct*sf,
            (zg*W - zb*B)*st + (xg*W - xb*B)*ct*cf,
            -(xg*W - xb*B)*ct*sf - (yg*W - yb*B)*st])

    def rhs(self, t, x, tau_fn, nu_c_fn=None):
        eta, nu = x[:6], x[6:]
        nu_c = np.zeros(6) if nu_c_fn is None else nu_c_fn(t)
        nu_r = nu - nu_c
        D = self.Dl + np.diag(self.Dq*np.abs(nu_r))
        nu_dot = self.Minv @ (tau_fn(t) - self.coriolis_force(nu_r) - D @ nu_r - self.g(eta))
        J = np.zeros((6, 6))
        J[:3, :3] = Rzyx(*eta[3:])
        J[3:, 3:] = Tzyx(eta[3], eta[4])
        return np.concatenate([J @ nu, nu_dot])

    def simulate(self, tau_fn, t_end, x0=None, nu_c_fn=None, dt=0.02):
        x0 = np.zeros(12) if x0 is None else x0
        te = np.arange(0, t_end + dt/2, dt)
        sol = solve_ivp(self.rhs, (0, t_end), x0, t_eval=te, args=(tau_fn, nu_c_fn),
                        method='RK45', rtol=1e-8, atol=1e-10, max_step=0.05)
        return sol.t, sol.y.T
