"""Run every controller on every trajectory x slip scenario x seed with the shared simulator.

Usage (from the repository root):
    python -m experiments.run_experiments --controllers open_loop lyapunov
    python -m experiments.run_experiments --controllers open_loop lyapunov nmpc nn
    python -m experiments.run_experiments --controllers nmpc --scenarios S0 S2 --seeds 0 1 --append

Controllers are looked up in experiments/config.py (CONTROLLERS); "module:Class" also works.

Outputs:
    results/raw/runs.csv                  one row of metrics per run
    results/raw/timeseries/*.csv          full time series for the seeds in config.TIMESERIES_SEEDS
"""
import argparse
import importlib
import os

import numpy as np
import pandas as pd

from experiments import config
from sim.metrics import compute_metrics
from sim.simulator import simulate

KEY = ["controller", "trajectory", "scenario", "seed"]


def load_controller(name):
    spec = config.CONTROLLERS.get(name, name)
    if ":" not in spec:
        raise SystemExit(f"unknown controller {name!r}; add it to CONTROLLERS in experiments/config.py")
    module_name, class_name = spec.split(":")
    try:
        module = importlib.import_module(module_name)
    except ModuleNotFoundError as err:
        raise SystemExit(f"controller {name!r}: cannot import {module_name} ({err})")
    return getattr(module, class_name)()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--controllers", nargs="+", required=True,
                    help="names from CONTROLLERS in experiments/config.py, e.g. open_loop lyapunov nmpc nn")
    ap.add_argument("--trajectories", nargs="+", default=list(config.TRAJECTORIES))
    ap.add_argument("--scenarios", nargs="+", default=list(config.SCENARIOS))
    ap.add_argument("--seeds", nargs="+", type=int, default=config.SEEDS)
    ap.add_argument("--append", action="store_true",
                    help="keep the existing rows in runs.csv (rows of the same runs are replaced)")
    args = ap.parse_args()
    os.makedirs(config.TIMESERIES_DIR, exist_ok=True)

    records = []
    for ctrl_name in args.controllers:
        controller = load_controller(ctrl_name)
        for traj_name in args.trajectories:
            for scen in args.scenarios:
                for seed in args.seeds:
                    log = simulate(controller, config.TRAJECTORIES[traj_name](), scen, seed)
                    completed = bool(np.all(np.isfinite(log["x"])) and np.all(np.isfinite(log["y"])))
                    records.append({"controller": ctrl_name, "trajectory": traj_name, "scenario": scen,
                                    "seed": seed, **compute_metrics(log), "completed": completed})
                    if seed in config.TIMESERIES_SEEDS:
                        pd.DataFrame(log).to_csv(
                            os.path.join(config.TIMESERIES_DIR, f"{ctrl_name}_{traj_name}_{scen}_seed{seed}.csv"),
                            index=False, float_format="%.6g")
                ep = np.mean([r["E_p"] for r in records[-len(args.seeds):]])
                print(f"  {ctrl_name:10s} {traj_name:8s} {scen}: E_p = {100 * ep:.2f} cm")

    new = pd.DataFrame(records)
    if args.append and os.path.exists(config.RAW_RUNS_CSV):
        old = pd.read_csv(config.RAW_RUNS_CSV)
        old = old.merge(new[KEY], on=KEY, how="left", indicator=True)
        old = old[old["_merge"] == "left_only"].drop(columns="_merge")
        new = pd.concat([old, new], ignore_index=True)
    new.to_csv(config.RAW_RUNS_CSV, index=False, float_format="%.6g")
    print(f"saved {len(records)} runs -> {config.RAW_RUNS_CSV}")


if __name__ == "__main__":
    main()
