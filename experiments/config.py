"""Experiment configuration: every number used in the experiments lives here.

Values follow the group's modelling draft ("Draft Pemodelan", Sections 5, 7, 8).
Change a value here and every script picks it up; do not hard-code numbers elsewhere.
"""
import math

# ---------------------------------------------------------------- robot (Section 8)
ROBOT = {
    "r": 0.05,          # wheel radius [m]
    "b": 0.30,          # wheel separation [m]
    "omega_max": 15.0,  # wheel speed limit [rad/s]
}
TS = 0.02               # sampling time [s]

# ------------------------------------------------------- trajectories (Section 5)
TRAJECTORIES = {
    "circle": {"type": "circle", "R": 1.0, "Omega": 0.30},
    "figure8": {"type": "figure8", "A": 1.5, "B": 0.75, "Omega": 0.20},
}


def period(traj_name):
    """Period T of a reference trajectory [s]."""
    return 2.0 * math.pi / TRAJECTORIES[traj_name]["Omega"]


N_LAPS = 2              # simulate 2T per run


def duration(traj_name):
    return N_LAPS * period(traj_name)


# ------------------------------------------------------ slip scenarios (Section 7)
# i_R, i_L = slip ratios of the right/left wheel, 0 <= i < 1.
SCENARIOS = {
    "S0": {"desc": "no slip", "kind": "constant", "i_R": 0.0, "i_L": 0.0},
    "S1": {"desc": "equal slip", "kind": "constant", "i_R": 0.10, "i_L": 0.10},
    "S2": {"desc": "unequal slip", "kind": "constant", "i_R": 0.20, "i_L": 0.0},
    # slippery patch: i_R = 0.20 only for T/3 <= t <= 2T/3 (first lap only)
    "S3": {"desc": "slippery patch", "kind": "patch", "i_R": 0.20, "i_L": 0.0,
           "t_start_frac": 1 / 3, "t_end_frac": 2 / 3},
    # random slip per wheel in [0, i_max], re-drawn every hold_time seconds
    "S4": {"desc": "random slip", "kind": "random", "i_max": 0.30, "hold_time": 1.0},
}

# ------------------------------------------------------ initial condition & seeds
SEEDS = list(range(10))         # every scenario runs with these 10 seeds
INIT_OFFSET = {
    "pos": 0.10,                # dx, dy ~ U[-0.10, 0.10] m
    "theta": 0.17,              # dtheta ~ U[-0.17, 0.17] rad (~10 deg)
}

# ------------------------------------------------------------------ outputs
RESULTS_DIR = "results"
RAW_RUNS_CSV = "results/raw/runs.csv"
TIMESERIES_DIR = "results/raw/timeseries"
TIMESERIES_SEEDS = [0]          # full time series are saved only for these seeds
