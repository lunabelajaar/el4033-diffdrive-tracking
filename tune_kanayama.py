"""Tuning gain Kanayama dengan grid search.

kth = 2 sqrt(ky) (redaman kritis dari linearisasi), jadi hanya kx dan ky yang dicari.
Dipilih gain dengan E_p rata-rata terkecil yang tidak pernah membuat roda saturasi.
Seed tuning (100-102) dipisah dari seed pengujian (0-9).
"""
import csv, itertools
import numpy as np
from sim.trajectories import TRAJECTORIES
from sim.simulator import simulate
from sim.metrics import compute_metrics
from controllers.kanayama import Kanayama


def main():
    rows = []
    for kx, ky in itertools.product([0.5, 1, 2, 4, 8], [4, 9, 16, 36, 64]):
        kth = 2 * ky**0.5
        m = [compute_metrics(simulate(Kanayama(kx, ky, kth), T(), s, seed))
             for T in TRAJECTORIES.values()
             for s in ("S0", "S2", "S4") for seed in (100, 101, 102)]
        rows.append([kx, ky, kth, np.mean([r["E_p"] for r in m]),
                     max(r["sat_pct"] for r in m)])
    with open("results/tuning_kanayama.csv", "w", newline="") as f:
        csv.writer(f).writerows([["kx", "ky", "kth", "E_p_mean", "sat_pct_max"], *rows])
    best = min((r for r in rows if r[4] == 0), key=lambda r: r[3])
    print("Gain terpilih: kx=%g ky=%g kth=%g, E_p=%.4f m" % tuple(best[:4]))


if __name__ == "__main__":
    main()
