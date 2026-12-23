"""Uji closed-loop kontroler NN di simulator bersama, dibandingkan dengan Lyapunov dan NMPC.

    python evaluate_nn.py

1. S0-S4, dua trajektori, seed 0-9  -> results/nn_closed_loop_metrics.csv (satu baris per run)
2. offset awal besar dan noise pose (sama dengan run_nmpc.py) -> results/nn_robustness.csv
"""
import numpy as np
import pandas as pd

import run_nmpc as R
from controllers.kanayama import Kanayama
from controllers.nmpc import NMPC
from controllers.nn import NNController
from experiments.config import SCENARIOS, SEEDS, TRAJECTORIES
from sim.metrics import compute_metrics
from sim.simulator import simulate

CTRL = {"lyapunov": Kanayama, "nmpc": NMPC, "nn": NNController}


def closed_loop():
    rows = []
    for name, C in CTRL.items():
        c = C()
        for tn, T in TRAJECTORIES.items():
            for sc in SCENARIOS:
                for seed in SEEDS:
                    m = compute_metrics(simulate(c, T(), sc, seed))
                    rows.append(dict(controller=name, trajectory=tn, scenario=sc, seed=seed, **m))
    df = pd.DataFrame(rows)
    df.to_csv("results/nn_closed_loop_metrics.csv", index=False, float_format="%.6g")
    g = df.groupby(["trajectory", "scenario", "controller"])["E_p"]
    print("RMSE posisi [cm], mean +- std, 10 seed")
    print((100 * g.mean()).map("{:.2f}".format).str.cat((100 * g.std()).map("{:.2f}".format), sep=" +- ")
          .unstack()[list(CTRL)])
    print(df.groupby("controller")[["J_u", "sat_pct", "t_c_ms", "t_c_max_ms"]].mean().round(3))
    return df


def robustness():
    R.CTRL = {"Lyapunov": (Kanayama, None, None), "NMPC": (NMPC, None, None),
              "NN": (NNController, None, None)}
    R.rows.clear()
    R.large_offset()                                  # offset awal 0.5 m dan 1 m, tanpa slip
    for mm in (0, 1, 2, 5, 10):                       # noise pose, lingkaran S2, putaran ke-2
        for n, (C, _, _) in R.CTRL.items():
            y = [R.half_rmse(simulate(R.Noisy(C(), mm / 1000, s), R.Circle(), "S2", s)) for s in range(5)]
            R.rows.append(["noise_rmse_cm", f"{mm} mm", n, np.mean(y)])
    df = pd.DataFrame(R.rows, columns=["uji", "kondisi", "kontroler", "nilai"])
    df.to_csv("results/nn_robustness.csv", index=False, float_format="%.6g")
    print(df.pivot_table(index=["uji", "kondisi"], columns="kontroler", values="nilai", sort=False).round(3))
    return df


if __name__ == "__main__":
    closed_loop()
    robustness()
