"""Tuning bobot dan horizon NMPC dengan grid search.

Seed 100-102 dan skenario S0, S2, S4, sama dengan tune_kanayama.py.
Beberapa kondisi (angka 8, seed 101) menyentuh batas roda untuk SEMUA kandidat bobot,
karena offset awalnya besar. Maka aturannya: E_p rata-rata terkecil di antara kandidat
yang hanya menyentuh batas pada kondisi yang tidak terhindarkan itu.
"""
import csv, itertools
from multiprocessing import Pool
import numpy as np
from controllers.nmpc import NMPC
from sim.metrics import compute_metrics
from sim.params import W_MAX
from sim.simulator import simulate
from sim.trajectories import TRAJECTORIES


def job(a):
    sweep, N, qp, qth = a
    c = NMPC(N=N, q=(qp, qp, qth))
    logs = [simulate(c, T(), s, seed) for T in TRAJECTORIES.values()
         for s in ("S0", "S2", "S4") for seed in (100, 101, 102)]
    m = [compute_metrics(l) for l in logs]
    touch = [np.mean(np.maximum(abs(l["wR_cmd"]), abs(l["wL_cmd"])) >= W_MAX - 1e-3) for l in logs]
    hit = frozenset(i for i, x in enumerate(touch) if x > 0)      # run yang menyentuh batas
    return [sweep, N, qp, qth, np.mean([r["E_p"] for r in m]), 100 * np.mean(touch), hit]


def main():
    with Pool() as p:
        rows = p.map(job, [("bobot", 10, a, b) for a, b in
                           itertools.product((10., 30., 100., 300.), (0.3, 1., 3.))], chunksize=1)
        unavoidable = frozenset.intersection(*[r[6] for r in rows])
        best = min((r for r in rows if r[6] <= unavoidable), key=lambda r: r[4])
        print("Kondisi yang selalu menyentuh batas:", sorted(unavoidable), "dari 18")
        print("Bobot terpilih: q_p=%g q_th=%g, E_p=%.5f m" % (best[2], best[3], best[4]))
        rows += p.map(job, [("horizon", N, best[2], best[3]) for N in (3, 5, 20, 30)], chunksize=1)
    rows = [r[:6] + [len(r[6])] for r in rows]
    with open("results/tuning_nmpc.csv", "w", newline="") as f:
        csv.writer(f).writerows([["sweep", "N", "q_p", "q_th", "E_p_mean", "touch_limit_pct_mean", "n_touch_runs"], *rows])
    for r in rows:
        print(*[x if isinstance(x, str) else round(float(x), 5) for x in r])


if __name__ == "__main__":
    main()
