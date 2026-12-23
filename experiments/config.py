"""Experiment configuration.

Robot and simulation parameters (r, b, wheel limit, T_s, duration, initial offsets) live in
sim/params.py, trajectories in sim/trajectories.py and slip scenarios in sim/slip.py.
This file only adds what the experiments need on top: which controllers to run, the seeds,
and where to write the results.
"""
from sim.slip import SCENARIOS  # noqa: F401  (re-exported for the scripts)
from sim.trajectories import TRAJECTORIES  # noqa: F401

# Controllers: name used on the command line -> "module:Class".
# The class is created with no arguments and must have compute(t, pose, traj) -> (v_c, w_c)
# and, if it keeps internal state, reset(). See sim/simulator.py.
CONTROLLERS = {
    "open_loop": "controllers.kanayama:OpenLoop",
    "lyapunov": "controllers.kanayama:Kanayama",
    "nmpc": "controllers.nmpc:NMPC",
    "nmpc_of": "controllers.nmpc:NMPCOffsetFree",  # NMPC + slip estimation
    "nn": "controllers.nn:NNController",        # to be added by the NN owner
}

SCENARIO_DESC = {
    "S0": "no slip",
    "S1": "equal slip",
    "S2": "unequal slip",
    "S3": "slippery patch",
    "S4": "random slip",
}

SEEDS = list(range(10))         # evaluation seeds (tuning and training must use others)
TIMESERIES_SEEDS = [0]          # full time series are saved only for these seeds

RESULTS_DIR = "results"
RAW_RUNS_CSV = "results/raw/runs.csv"
TIMESERIES_DIR = "results/raw/timeseries"
