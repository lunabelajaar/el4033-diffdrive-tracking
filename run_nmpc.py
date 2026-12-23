"""Uji khusus NMPC di luar eksperimen utama:
1. sisa error pada lingkaran dengan slip konstan: rumus vs simulasi
2. noise pose (S2, lingkaran)      3. offset awal besar (batas roda aktif)
Keluaran: results/nmpc_analysis.csv dan results/nmpc_*.png
"""
import csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import sim.simulator as S
from controllers.kanayama import Kanayama
from controllers.nmpc import NMPC, NMPCOffsetFree, error_model, slip_matrix
from sim.params import TS, W_MAX
from sim.trajectories import Circle

CTRL = {"Lyapunov": (Kanayama, "#257de0", "-"), "NMPC": (NMPC, "#f47230", "--"),
        "NMPC offset-free": (NMPCOffsetFree, "#7e5bd6", "-")}
PLOTTED = ("NMPC", "NMPC offset-free")     # yang digambar; Lyapunov hanya dihitung untuk CSV
rows = []
half_rmse = lambda l: 100 * float(np.sqrt((l["ex"]**2 + l["ey"]**2)[len(l["t"]) // 2:].mean()))
err = lambda l: 100 * np.hypot(l["ex"], l["ey"])


class Noisy:
    """Menambah noise ke pose yang diterima kontroler."""
    def __init__(self, c, sig, seed):
        self.c, self.sig, self.seed = c, sig, seed

    def reset(self):
        self.rng = np.random.default_rng([self.seed, 7])
        if hasattr(self.c, "reset"):
            self.c.reset()

    def compute(self, t, pose, traj):
        n = self.rng.normal(size=3) * (self.sig, self.sig, 2 * self.sig)
        return self.c.compute(t, tuple(np.array(pose) + n), traj)


def steady_state():
    c = NMPC()
    Ap, Bp = error_model(0.3, 0.3, c.Tp)
    K = np.linalg.solve(c.R + Bp.T @ c.P @ Bp, Bp.T @ c.P @ Ap)
    A, B = error_model(0.3, 0.3, TS)
    print("K =\n", K.round(3), "\nradius spektral tanpa slip:", max(abs(np.linalg.eigvals(A - B @ K))).round(4))
    for s, i in {"S1": (.1, .1), "S2": (.2, 0.)}.items():
        G = np.array(slip_matrix(*i))
        e = np.linalg.solve(np.eye(3) - A + B @ G @ K, B @ (G - np.eye(2)) @ [0.3, 0.3])
        rows.append(["sisa_error_cm", s, "NMPC rumus", 100 * float(np.hypot(e[0], e[1]))])
        for n in ("NMPC", "NMPC offset-free"):
            rows.append(["sisa_error_cm", s, n, err(S.simulate(CTRL[n][0](), Circle(), s, 0))[-1]])


def noise():
    fig, ax = plt.subplots(figsize=(3.6, 2.2))
    levels = (0, 1, 2, 5, 10)
    for n, (C, col, ls) in CTRL.items():
        y = [np.mean([half_rmse(S.simulate(Noisy(C(), mm / 1000, s), Circle(), "S2", s)) for s in range(5)])
             for mm in levels]
        rows.extend(["noise_rmse_cm", f"{mm} mm", n, v] for mm, v in zip(levels, y))
        if n in PLOTTED:
            ax.plot(levels, y, color=col, ls=ls, marker="o", ms=4, label=n)
    ax.set(xlabel="Position noise std. dev. (mm)", ylabel="Position RMSE, lap 2 (cm)", ylim=(0, 3))
    ax.legend(frameon=False, ncol=3, loc="upper center", fontsize=6.5); ax.grid(color="#e3e3e3"); ax.spines[["top", "right"]].set_visible(False)
    fig.savefig("results/nmpc_noise.png", dpi=250, bbox_inches="tight"); plt.close(fig)


def large_offset():
    for d in (0.5, 1.0):
        for n, (C, _, _) in CTRL.items():
            settle, over, hit = [], [], []
            for k in range(5):
                a = 2 * np.pi * k / 5 + 0.3
                traj, start = Circle(), [True]
                ref0 = traj.ref
                def ref(t, ref0=ref0, start=start, a=a, d=d):
                    r = ref0(t)
                    if start[0]:                       # panggilan pertama = pose awal robot
                        start[0] = False
                        return (r[0] + d * np.cos(a), r[1] + d * np.sin(a), *r[2:])
                    return r
                traj.ref = ref
                l = S.simulate(C(), traj, "S0", 0, offset=False)
                w = np.maximum(abs(l["wR_cmd"]), abs(l["wL_cmd"]))[:int(0.6 * traj.T / TS)]
                settle.append((np.where(err(l) > 2)[0][-1] + 1) * TS)
                over.append(100 * np.mean(w > W_MAX + 1e-3)); hit.append(w.max())
            rows.append(["offset_waktu_ke_2cm_s", f"{d} m", n, np.mean(settle)])
            rows.append(["offset_langkah_melebihi_batas_pct", f"{d} m", n, np.mean(over)])
            rows.append(["offset_perintah_roda_maks", f"{d} m", n, np.max(hit)])


def figure_error():
    titles = {"S1": "S1: equal slip", "S2": "S2: unequal slip", "S3": "S3: slippery patch", "S4": "S4: random slip"}
    fig, ax = plt.subplots(2, 2, figsize=(5.6, 3.9), sharex=True, sharey=True, layout="constrained")
    for a, (s, ttl) in zip(ax.flat, titles.items()):
        for n in PLOTTED:
            C, col, ls = CTRL[n]
            l = S.simulate(C(), Circle(), s, 0)
            a.plot(l["t"], err(l), color=col, ls=ls, lw=1.3, label=n)
        a.set_title(ttl, fontsize=9); a.grid(color="#e3e3e3"); a.spines[["top", "right"]].set_visible(False)
    for a in ax[1]: a.set_xlabel("Time (s)")
    for a in ax[:, 0]: a.set_ylabel("Position error (cm)")
    ax[0, 0].set_ylim(0, 5)                     # transien awal (sampai 10 cm) dipotong
    fig.legend(*ax[0, 0].get_legend_handles_labels(), loc="outside upper center", ncol=3, frameon=False)
    fig.savefig("results/nmpc_error_circle.png", dpi=250); plt.close(fig)


if __name__ == "__main__":
    figure_error(); steady_state(); noise(); large_offset()
    with open("results/nmpc_analysis.csv", "w", newline="") as f:
        csv.writer(f).writerows([["uji", "kondisi", "kontroler", "nilai"], *rows])
    for r in rows:
        print(*r[:3], round(float(r[3]), 4))
