"""Data demonstrasi NMPC untuk melatih kontroler NN (behaviour cloning).

Input (9): e_x, e_y, e_th dalam kerangka ROBOT, lalu v_r, w_r pada t, t+0.5 s, t+1.0 s
Output (2): v_c, w_c dari NMPC nominal
Dibagi per seed: latih 1000-1007, validasi 1008-1009, uji 1010-1011.
Seed pengujian 0-9 dan seed tuning 100-102 tidak dipakai.
Offset awal dua kali lebih besar dari pengujian supaya data mencakup tepinya.
"""
import os
import numpy as np
import sim.simulator as S
from controllers.nmpc import NMPC
from sim.slip import SCENARIOS
from sim.trajectories import TRAJECTORIES

PREVIEW = (0.0, 0.5, 1.0)


def features(t, pose, traj):
    e = S.tracking_error(pose, traj.ref(t))
    return [*e, *[x for p in PREVIEW for x in traj.ref(t + p)[3:]]]


def main():
    S.N_LAPS, S.OFFSET_XY, S.OFFSET_TH = 1, 2 * S.OFFSET_XY, 2 * S.OFFSET_TH
    X, Y, seeds, c = [], [], [], NMPC()
    for T in TRAJECTORIES.values():
        traj = T()
        for scen in SCENARIOS:
            for seed in range(1000, 1012):
                l = S.simulate(c, traj, scen, seed)
                for k in [*range(200), *range(200, len(l["t"]), 4)]:   # transien awal utuh
                    X.append(features(l["t"][k], (l["x"][k], l["y"][k], l["th"][k]), traj))
                    Y.append((l["v_c"][k], l["w_c"][k])); seeds.append(seed)
    X, Y, seeds = np.array(X, "f4"), np.array(Y, "f4"), np.array(seeds)
    out = {}
    for name, a, b in (("train", 1000, 1007), ("val", 1008, 1009), ("test", 1010, 1011)):
        m = (seeds >= a) & (seeds <= b)
        out["X_" + name], out["Y_" + name] = X[m], Y[m]
        print(name, m.sum())
    os.makedirs("data", exist_ok=True)
    np.savez_compressed("data/nmpc_demos.npz", **out)


if __name__ == "__main__":
    main()
