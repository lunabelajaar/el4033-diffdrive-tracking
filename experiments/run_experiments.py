"""Run every controller on every trajectory x slip scenario x seed and save the results.

Usage (from the repository root):
    python -m experiments.run_experiments --controllers open_loop
    python -m experiments.run_experiments --controllers open_loop lyapunov nmpc nn
    python -m experiments.run_experiments --controllers open_loop --scenarios S0 S2 --seeds 0 1 --stub

Outputs:
    results/raw/runs.csv                  one row of metrics per run
    results/raw/timeseries/*.csv          full time series for the seeds in config.TIMESERIES_SEEDS
"""
import argparse
import importlib
import math
import os
import time
import warnings

import numpy as np
import pandas as pd

from experiments import config


# ------------------------------------------------------------------ loaders
def load_sim(force_stub=False):
    """Use member 1's simulator in sim/ if it exists, otherwise the temporary stub."""
    if not force_stub:
        try:
            from sim.robot import Robot
            from sim.trajectories import make_reference
            return Robot, make_reference, "sim"
        except ImportError:
            warnings.warn("sim/ not ready yet, using experiments/stubs instead")
    from experiments.stubs.robot import Robot
    from experiments.stubs.trajectories import make_reference
    return Robot, make_reference, "stub"


def load_controller(name):
    """controllers/<name>.py must define make_controller(robot_params, ts)."""
    module = importlib.import_module(f"controllers.{name}")
    return module.make_controller(config.ROBOT, config.TS)


# ------------------------------------------------------------------ helpers
def wrap(a):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def initial_state(ref0, seed):
    rng = np.random.default_rng(10_000 + seed)   # separate stream from the slip noise
    p, q = config.INIT_OFFSET["pos"], config.INIT_OFFSET["theta"]
    dx, dy = rng.uniform(-p, p, size=2)
    dth = rng.uniform(-q, q)
    return [ref0[0] + dx, ref0[1] + dy, wrap(ref0[2] + dth)]


# ------------------------------------------------------------------ one run
def run_once(controller, Robot, make_reference, traj_name, scen_name, seed):
    ref = make_reference(config.TRAJECTORIES[traj_name])
    T = config.period(traj_name)
    sim = Robot(config.ROBOT, config.SCENARIOS[scen_name], seed, T)
    if hasattr(controller, "reset"):
        controller.reset()

    ts = config.TS
    n_steps = int(round(config.duration(traj_name) / ts))
    state = initial_state(ref(0.0), seed)
    rows = []
    for k in range(n_steps):
        t = k * ts
        r = ref(t)
        tic = time.perf_counter()
        u = controller(state, r, t)
        t_c = time.perf_counter() - tic
        rows.append([t, *state, *r[:3], float(u[0]), float(u[1]), t_c])
        state = sim.step(state, u, ts)
        rows[-1].extend([sim.last["wR_cmd"], sim.last["wL_cmd"], sim.last["wR"], sim.last["wL"],
                         sim.last["i_R"], sim.last["i_L"]])
        if not all(math.isfinite(s) for s in state):
            break

    ts_df = pd.DataFrame(rows, columns=["t", "x", "y", "theta", "x_r", "y_r", "theta_r",
                                        "v_c", "omega_c", "t_c",
                                        "wR_cmd", "wL_cmd", "wR", "wL", "i_R", "i_L"])
    ts_df["e_pos"] = np.hypot(ts_df.x_r - ts_df.x, ts_df.y_r - ts_df.y)
    ts_df["e_theta"] = [wrap(a) for a in ts_df.theta_r - ts_df.theta]
    return ts_df, len(rows) == n_steps


def metrics(ts_df, completed):
    w_max = config.ROBOT["omega_max"]
    saturated = (ts_df.wR_cmd.abs() >= w_max) | (ts_df.wL_cmd.abs() >= w_max)
    return {
        "E_p": float(np.sqrt(np.mean(ts_df.e_pos ** 2))),          # position RMSE [m]
        "E_theta": float(np.sqrt(np.mean(ts_df.e_theta ** 2))),    # heading RMSE [rad]
        "E_max": float(ts_df.e_pos.max()),                         # max position error [m]
        "J_u": float(np.mean(ts_df.wR ** 2 + ts_df.wL ** 2)),      # control effort [(rad/s)^2]
        "eta_sat": float(100 * saturated.mean()),                  # saturated steps [%]
        "t_c_mean_ms": float(1e3 * ts_df.t_c.mean()),              # computation time per step
        "t_c_max_ms": float(1e3 * ts_df.t_c.max()),
        "completed": bool(completed),
    }


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--controllers", nargs="+", required=True,
                    help="module names in controllers/, e.g. open_loop lyapunov nmpc nn")
    ap.add_argument("--trajectories", nargs="+", default=list(config.TRAJECTORIES))
    ap.add_argument("--scenarios", nargs="+", default=list(config.SCENARIOS))
    ap.add_argument("--seeds", nargs="+", type=int, default=config.SEEDS)
    ap.add_argument("--stub", action="store_true", help="force the temporary simulator stub")
    ap.add_argument("--append", action="store_true",
                    help="keep existing rows in runs.csv (rows of the same runs are replaced)")
    args = ap.parse_args()

    Robot, make_reference, sim_source = load_sim(args.stub)
    os.makedirs(config.TIMESERIES_DIR, exist_ok=True)
    print(f"simulator: {sim_source}")

    records = []
    for ctrl_name in args.controllers:
        controller = load_controller(ctrl_name)
        for traj in args.trajectories:
            for scen in args.scenarios:
                for seed in args.seeds:
                    ts_df, ok = run_once(controller, Robot, make_reference, traj, scen, seed)
                    m = metrics(ts_df, ok)
                    records.append({"controller": ctrl_name, "trajectory": traj, "scenario": scen,
                                    "seed": seed, "simulator": sim_source, **m})
                    if seed in config.TIMESERIES_SEEDS:
                        ts_df.to_csv(os.path.join(config.TIMESERIES_DIR,
                                                  f"{ctrl_name}_{traj}_{scen}_seed{seed}.csv"),
                                     index=False, float_format="%.6g")
                print(f"  {ctrl_name:10s} {traj:8s} {scen}: "
                      f"E_p = {np.mean([r['E_p'] for r in records[-len(args.seeds):]]):.4f} m")

    new = pd.DataFrame(records)
    if args.append and os.path.exists(config.RAW_RUNS_CSV):
        old = pd.read_csv(config.RAW_RUNS_CSV)
        key = ["controller", "trajectory", "scenario", "seed"]
        old = old.merge(new[key], on=key, how="left", indicator=True)
        old = old[old["_merge"] == "left_only"].drop(columns="_merge")
        new = pd.concat([old, new], ignore_index=True)
    new.to_csv(config.RAW_RUNS_CSV, index=False, float_format="%.6g")
    print(f"saved {len(records)} runs -> {config.RAW_RUNS_CSV}")


if __name__ == "__main__":
    main()
