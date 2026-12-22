"""Evaluasi open loop vs Lyapunov: S0-S4, dua trajektori, 10 seed."""
import csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sim.trajectories import TRAJECTORIES
from sim.slip import SCENARIOS
from sim.simulator import simulate
from sim.metrics import compute_metrics
from controllers.kanayama import Kanayama, OpenLoop

CONTROLLERS = [OpenLoop(), Kanayama()]
COLOR = {"Open loop": "#eb6834", "Lyapunov": "#257de0"}
KEYS = ["E_p", "E_th", "E_max", "J_u", "sat_pct", "t_c_ms"]


def table():
    with open("results/metrics.csv", "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["trajectory", "scenario", "controller"]
                     + [f"{k}_{s}" for k in KEYS for s in ("mean", "std")])
        for tn, T in TRAJECTORIES.items():
            for sc in SCENARIOS:
                for c in CONTROLLERS:
                    m = [compute_metrics(simulate(c, T(), sc, s)) for s in range(10)]
                    vals = [g([r[k] for r in m]) for k in KEYS
                            for g in (np.mean, lambda a: np.std(a, ddof=1))]
                    out.writerow([tn, sc, c.name] + [f"{v:.5g}" for v in vals])
                    print(f"{tn:8s}{sc:4s}{c.name:10s} E_p={vals[0]:.4f}+-{vals[1]:.4f}"
                          f"  E_th={vals[2]:.4f}  E_max={vals[4]:.4f}  sat={vals[8]:.2f}%")


def figures():
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False,
                         "axes.spines.right": False, "axes.edgecolor": "#898781"})
    fig, ax = plt.subplots(2, 2, figsize=(7.2, 6.4), layout="constrained")
    for i, (tn, title) in enumerate([("circle", "Lingkaran"), ("figure8", "Angka 8")]):
        for j, sc in enumerate(("S2", "S4")):
            a = ax[i, j]
            for c in CONTROLLERS:
                L = simulate(c, TRAJECTORIES[tn](), sc, 0)
                a.plot(L["x"], L["y"], color=COLOR[c.name], lw=1.8, label=c.name)
            a.plot(L["xr"], L["yr"], "--", color="#0b0b0b", lw=1.1, label="Referensi")
            a.set_aspect("equal", "datalim")
            a.set_title(f"{title}, {'S2 (slip tidak sama)' if sc == 'S2' else 'S4 (slip acak)'}",
                        fontsize=9.5)
            a.set_xlabel("x (m)"); a.set_ylabel("y (m)"); a.grid(color="#e1e0d9", lw=.6)
    fig.legend(*ax[0, 0].get_legend_handles_labels(), loc="outside upper center",
               ncol=3, frameon=False)
    fig.savefig("results/trajectories.png", dpi=200); plt.close(fig)

    fig, ax = plt.subplots(1, 5, figsize=(10, 2.5), sharey=True, layout="constrained")
    for a, sc in zip(ax, SCENARIOS):
        for s in range(10):
            L = simulate(Kanayama(), TRAJECTORIES["circle"](), sc, s)
            a.plot(L["t"], 100*np.hypot(L["ex"], L["ey"]), color=COLOR["Lyapunov"], lw=.8, alpha=.5)
        a.set_title(sc, fontsize=9.5); a.set_xlabel("t (s)"); a.grid(color="#e1e0d9", lw=.6)
    ax[0].set_ylabel("Error posisi (cm)")
    fig.savefig("results/error_lyapunov_circle.png", dpi=200); plt.close(fig)


if __name__ == "__main__":
    table(); figures()
