"""Kontroler klasik 2: Nonlinear Model Predictive Control (NMPC) dengan CasADi.

Setiap langkah diselesaikan masalah optimasi (multiple shooting):
    min  1/2 sum_k |e_k|^2_Q + |G(i_hat) u_k - u_r,k|^2_R  + 1/2 |e_N|^2_P
    s.t. x_{k+1} = F(x_k, G(i_hat) u_k),  x_0 = pose terukur
         |w_R,k| <= W_MAX, |w_L,k| <= W_MAX
e_k = error pose dalam kerangka referensi, P = solusi persamaan Riccati.
Hanya u_0 yang dijalankan, lalu optimasi diulang pada langkah berikutnya.

NMPC           : nominal, menganggap tidak ada slip (i_hat = 0)
NMPCOffsetFree : i_hat diestimasi dari pose terukur dan perintah sebelumnya
"""
import casadi as ca
import numpy as np
from scipy.linalg import expm, solve_discrete_are

from sim.model import command_to_wheels, saturate, wrap
from sim.params import B as B_TRACK, R_WHEEL, TS, W_MAX

W_LIM = W_MAX - 1e-4        # sedikit di bawah batas, menampung toleransi solver

QP_OPTIONS = {
    "qrqp": {"print_iter": False, "print_header": False, "print_info": False},
    "qpoases": {"printLevel": "none", "sparse": True},
    "osqp": {"osqp": {"verbose": False, "eps_abs": 1e-7, "eps_rel": 1e-7}},
    "hpipm": {},
    "daqp": {},
}


def slip_matrix(i_r, i_l):
    """G(i): commanded [v, omega] -> actual [v, omega]."""
    s, d = 0.5 * (i_r + i_l), 0.5 * (i_r - i_l)
    return [[1 - s, -0.5 * B_TRACK * d], [-2 * d / B_TRACK, 1 - s]]


def error_model(vr, wr, dt):
    """Zero-order-hold linearisation of the tracking error in the reference frame.
    e = [longitudinal, lateral, heading] of (robot - reference)."""
    Ac = np.array([[0, wr, 0], [-wr, 0, vr], [0, 0, 0]])
    Bc = np.array([[1, 0], [0, 0], [0, 1.0]])
    M = expm(np.block([[Ac, Bc], [np.zeros((2, 5))]]) * dt)
    return M[:3, :3], M[:3, 3:]


class NMPC:
    name = "NMPC"

    def __init__(self, N=10, Tp=0.1, q=(30.0, 30.0, 0.3), r=(1.0, 0.1),
                 estimate_slip=False, L=0.10, solver="osqp"):
        self.N, self.Tp = N, Tp
        self.Q, self.R = np.diag(q).astype(float), np.diag(r).astype(float)
        self.estimate_slip, self.L = estimate_slip, L
        A, B = error_model(0.3, 0.3, Tp)
        self.P = solve_discrete_are(A, B, self.Q, self.R)
        self._build(solver)
        self.reset()

    # ---------------------------------------------------------------- problem
    def _build(self, solver):
        N, h = self.N, self.Tp
        X, U = ca.SX.sym("X", 3, N + 1), ca.SX.sym("U", 2, N)
        x0, Ref, slip = ca.SX.sym("x0", 3), ca.SX.sym("Ref", 5, N + 1), ca.SX.sym("i", 2)
        G = ca.vertcat(*[ca.horzcat(*row) for row in slip_matrix(slip[0], slip[1])])

        def F(x, u):                                  # midpoint rule, O(Tp^3) local error
            thm = x[2] + 0.5 * h * u[1]
            return x + h * ca.vertcat(u[0] * ca.cos(thm), u[0] * ca.sin(thm), u[1])

        def err(x, r):
            c, s = ca.cos(r[2]), ca.sin(r[2])
            dx, dy = x[0] - r[0], x[1] - r[1]
            return ca.vertcat(c * dx + s * dy, -s * dx + c * dy, x[2] - r[2])

        res, g_dyn, g_whl = [], [x0 - X[:, 0]], []    # res: stacked residuals, J = |res|^2 / 2
        Lq, Lr, Lp = (np.linalg.cholesky(M).T for M in (self.Q, self.R, self.P))
        for k in range(N):
            ueff = G @ U[:, k]
            e, du = err(X[:, k], Ref[:, k]), ueff - Ref[3:5, k]
            res += [Lq @ e, Lr @ du]
            g_dyn.append(F(X[:, k], ueff) - X[:, k + 1])
            g_whl += [(U[0, k] + 0.5 * B_TRACK * U[1, k]) / R_WHEEL,
                      (U[0, k] - 0.5 * B_TRACK * U[1, k]) / R_WHEEL]
        e = err(X[:, N], Ref[:, N])
        res = ca.vertcat(*res, Lp @ e)

        # stage-wise ordering keeps the KKT matrix banded
        z = ca.vertcat(*[ca.vertcat(X[:, k], U[:, k]) for k in range(N)], X[:, N])
        g = ca.vertcat(*g_dyn, *g_whl)
        p = ca.vertcat(x0, ca.vec(Ref), slip)
        ng = 3 * (N + 1)
        self.lbg = np.r_[np.zeros(ng), -W_LIM * np.ones(2 * N)]
        self.ubg = np.r_[np.zeros(ng), W_LIM * np.ones(2 * N)]
        nlp = dict(x=z, f=0.5 * ca.sumsqr(res), g=g, p=p)
        if solver == "ipopt":
            opts = {"print_time": False, "ipopt.print_level": 0, "ipopt.sb": "yes",
                    "ipopt.warm_start_init_point": "yes", "ipopt.mu_init": 1e-4,
                    "ipopt.tol": 1e-7}
            self.S = ca.nlpsol("S", "ipopt", nlp, opts)
        else:
            # Gauss-Newton Hessian Jr'Jr: always positive semidefinite, so every QP is convex
            Jr = ca.jacobian(res, z)
            lam_f, lam_g = ca.SX.sym("lam_f"), ca.SX.sym("lam_g", g.numel())
            H = ca.Function("H", [z, p, lam_f, lam_g], [lam_f * (Jr.T @ Jr)],
                            ["x", "p", "lam_f", "lam_g"], ["hess_gamma_x_x"])
            opts = {"print_time": False, "print_header": False, "print_iteration": False,
                    "print_status": False, "qpsol": solver, "hess_lag": H,
                    "tol_du": 1e-4, "tol_pr": 1e-6, "max_iter": 20, "error_on_fail": False,
                    "qpsol_options": dict(QP_OPTIONS[solver], error_on_fail=False)}
            self.S = ca.nlpsol("S", "sqpmethod", nlp, opts)

    def reset(self):
        self.z = self.lam = None
        self.i_hat = np.zeros(2)
        self.prev = None
        self.fail = 0
        self.iters = []

    # --------------------------------------------------------- slip observer
    def _observe(self, y):
        """i_hat+ = i_hat + L (i_meas - i_hat) from one measured pose increment."""
        if self.prev is not None:
            y0, wheel = self.prev
            dth = wrap(y[2] - y0[2])
            m = y0[2] + 0.5 * dth
            chord = (y[0] - y0[0]) * np.cos(m) + (y[1] - y0[1]) * np.sin(m)
            v = chord / TS / np.sinc(0.5 * dth / np.pi)
            eff = command_to_wheels(v, dth / TS)
            for j in range(2):
                if abs(wheel[j]) > 0.5:
                    i_meas = np.clip(1 - eff[j] / wheel[j], -0.2, 0.6)
                    self.i_hat[j] += self.L * (i_meas - self.i_hat[j])
        return np.clip(self.i_hat, 0.0, 0.6)

    # ----------------------------------------------------------- control law
    def compute(self, t, pose, traj):
        N = self.N
        y = np.asarray(pose, float)
        slip = self._observe(y) if self.estimate_slip else np.zeros(2)
        Ref = np.array([traj.ref(t + k * self.Tp) for k in range(N + 1)])
        Ref[:, 2] = np.unwrap(Ref[:, 2])
        x0 = y.copy()
        x0[2] = Ref[0, 2] + wrap(y[2] - Ref[0, 2])
        if self.z is None:
            z = np.c_[Ref[:, :3], Ref[:, 3:5]].ravel()[:-2]
        else:                                        # warm start, same 2*pi branch
            z = self.z.copy()
            z[2::5] += 2 * np.pi * np.round((Ref[0, 2] - z[2]) / (2 * np.pi))
        kw = {} if self.lam is None else dict(lam_g0=self.lam[0], lam_x0=self.lam[1])
        sol = self.S(x0=z, p=np.r_[x0, Ref.ravel(), slip], lbg=self.lbg, ubg=self.ubg, **kw)
        st = self.S.stats()
        self.iters.append(st["iter_count"])
        self.z = np.array(sol["x"]).ravel()
        self.lam = (sol["lam_g"], sol["lam_x"])
        if not st["success"]:
            self.fail += 1
        u = self.z[3:5].copy()
        if self.estimate_slip:
            self.prev = (y, [saturate(w) for w in command_to_wheels(*u)])
        return float(u[0]), float(u[1])


class NMPCOffsetFree(NMPC):
    name = "NMPC offset-free"

    def __init__(self, **kw):
        super().__init__(estimate_slip=True, **kw)
