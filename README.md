# Trajectory Tracking of a Differential-Drive Mobile Robot under Wheel Slip

EL4033 Robotics project (2026-2027/I). A differential-drive robot follows a reference
trajectory while its wheels slip by an amount the controller does not know. We compare
two classical controllers (Lyapunov-based, NMPC) with a deep-learning controller
(an MLP trained by behaviour cloning of the NMPC) on the same slip scenarios.

Report: (https://drive.google.com/file/d/1-29MO-f7EHaqnw4M2_KDTPxEgLud_e9_/view?usp=sharing) · Video: (https://youtu.be/x2eykyMwVhI)

## 1. Environment setup

Python 3.10 or newer.

```bash
git clone https://github.com/lunabelajaar/el4033-diffdrive-tracking.git
cd el4033-diffdrive-tracking
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

## 2. Repository structure

```
sim/              shared simulator: params.py (all robot/simulation parameters), model.py
                  (kinematics + wheel slip), trajectories.py, slip.py (scenarios S0-S4),
                  simulator.py (simulate, tracking_error), metrics.py
                  simulasi_wheel_slip.m + data_*.csv: MATLAB version of the model, used to
                  verify the Python simulator (same offsets and S4 slip sequence)
controllers/      one class per controller, all with the same interface (below):
                  kanayama.py (open loop, Lyapunov), nmpc.py, nn.py + nn_model.npz (NN weights)
experiments/      config.py (controllers, seeds, output paths), run_experiments.py, analyze.py
tune_kanayama.py  gain tuning of the Lyapunov controller
run_lyapunov.py   stand-alone evaluation of the Lyapunov controller vs open loop
tune_nmpc.py      weight and horizon tuning of the NMPC
run_nmpc.py       extra NMPC tests (residual error, noise, large offset)
make_dataset.py   NMPC demonstrations for the NN -> data/nmpc_demos.npz
MLP_Behavior_Cloning.ipynb  training of the NN controller (Colab/Jupyter, needs torch)
evaluate_nn.py    extra NN tests (closed loop, large offset, noise)
tests/test_sim.py checks of the simulator and the Lyapunov controller
docs/pemodelan.md modelling notes (kinematics, slip model, metrics)
results/          raw/ (CSV), tables/, figures/ from the experiment pipeline, plus the
                  outputs of the per-controller scripts (metrics.csv, tuning_*.csv,
                  nmpc_*, nn_*)
```

## 3. Shared interface

All controllers run through the same simulator, `sim.simulator.simulate`.

| Object | Signature |
|---|---|
| Pose | `(x, y, theta)` |
| Reference | `traj.ref(t) -> (x_r, y_r, theta_r, v_r, omega_r)`; can be evaluated for future `t` (e.g. an NMPC horizon) |
| Controller | a class with `compute(t, pose, traj) -> (v_c, omega_c)` and, if it keeps internal state, `reset()`. It never receives the slip ratios. |
| Simulator | `simulate(controller, traj, scenario, seed)` runs one episode and returns a log (dict of arrays: pose, reference, errors, wheel commands, slip, computation time) |
| Metrics | `sim.metrics.compute_metrics(log)` |

To add a controller, put the class in `controllers/` and register it in `CONTROLLERS` in
`experiments/config.py`, e.g. `"nmpc": "controllers.nmpc:NMPC"`. Robot and simulation
parameters are defined once in `sim/params.py`; the same seed gives the same initial offset
and slip sequence for every controller.

## 4. Reproducing the results

Run from the repository root:

```bash
# 1. run the controllers on all trajectories x scenarios x seeds (10 seeds: about 5 s for
#    open loop + Lyapunov; NMPC takes longer)
python -m experiments.run_experiments --controllers open_loop lyapunov nmpc nn

# 2. build the tables and figures
python -m experiments.analyze
```

The main comparison uses the four controllers above. `nmpc_of` (offset-free NMPC) is registered
in `experiments/config.py` but is an extra analysis of the NMPC section, so it is left out of
this run. Run the simulator checks with `python -m tests.test_sim`.

Useful options of `run_experiments`:

| Option | Meaning |
|---|---|
| `--controllers open_loop lyapunov` | run only the controllers that are ready |
| `--trajectories circle` | run a subset of trajectories |
| `--scenarios S0 S2` | run a subset of slip scenarios |
| `--seeds 0 1 2` | run a subset of seeds |
| `--append` | add to the existing `runs.csv` instead of overwriting it (e.g. to add NMPC later) |

### Experiment design

| Item | Value |
|---|---|
| Trajectories | circle (R = 1.0 m, T = 20.9 s), figure-8 (A = 1.5 m, B = 0.75 m, T = 31.4 s) |
| Duration | 2 laps (2T) |
| Sampling time | T_s = 0.02 s |
| Slip scenarios | S0 none · S1 equal (0.10) · S2 unequal (i_R = 0.20) · S3 slippery patch (i_R = 0.20 for T/3 ≤ t ≤ 2T/3) · S4 random in [0, 0.30], re-drawn every 1 s |
| Seeds | 10 per scenario; each seed sets a random initial offset (±0.10 m, ±0.17 rad) and, in S4, the slip sequence |

### Metrics

| Metric | Meaning |
|---|---|
| `E_p` | position RMSE [m] |
| `E_th` | heading RMSE [rad] (angle error wrapped to [-π, π]) |
| `E_max` | maximum position error [m] |
| `J_u` | control effort, mean of ω_R² + ω_L² [(rad/s)²] |
| `sat_pct` | share of steps where a commanded wheel speed hits ω_max [%] |
| `t_c_ms` | controller computation time per step [ms]; real-time if below T_s |

### Outputs

| File | Content |
|---|---|
| `results/raw/runs.csv` | one row of metrics per run |
| `results/raw/timeseries/*.csv` | full time series of seed 0 |
| `results/tables/summary.csv`, `summary.md` | mean ± std per controller × trajectory × scenario |
| `results/tables/table_*.tex` | LaTeX tables for the report (best mean in bold) |
| `results/figures/*.pdf`, `*.png` | metric bar charts (log scale when open loop is included), computation time, paths, error over time (closed-loop controllers); `paths_grid` (report: S2 and S4 on both trajectories, closed-loop controllers, zoomed with insets) and `paths_grid_with_open_loop` (video) |

### Main results

Final run: 4 controllers × 2 trajectories × 5 scenarios × 10 seeds = 400 runs. Computation
times were measured on one laptop (AMD Ryzen 7 6800U, 16 GB RAM, Windows 11, Python 3.11.5).

| Controller | Position RMSE over all 10 conditions (cm) | Position RMSE in S2, unequal slip (cm) | Mean computation time per step |
|---|---|---|---|
| Open loop | 14.1 – 497.9 | 480.6 | 0.97 µs |
| Lyapunov | 0.72 – 5.58 | 5.30 | 1.6 µs |
| NMPC | 0.57 – 2.34 | 2.20 | 564 µs |
| NN (behaviour cloning) | 0.57 – 2.33 | 2.20 | 31 µs |

S2 values are the mean of the circle and the figure-8. No controller saturates the wheels
(η_sat = 0%). NMPC reduces the position RMSE of the Lyapunov controller by 22% to 59%, and the
NN matches NMPC to within 0.3% while being about 18 times faster. Full tables:
`results/tables/summary.md`.

## 5. Controllers

Every controller receives the measured pose and the reference at each step and returns the
commanded velocities (v_c, ω_c). None of them knows the slip ratios.

### 5.1 Open loop (baseline)

Class `OpenLoop` in `controllers/kanayama.py`. Sends the reference velocities (v_r, ω_r) directly and
ignores the tracking error. It shows how far slip alone pushes the robot off the path.

### 5.2 Lyapunov controller (Kanayama et al., 1990)

Class `Kanayama` in `controllers/kanayama.py`. With the tracking error (e_x, e_y, e_θ) expressed in the
robot frame:

```
v_c = v_r cos(e_θ) + k_x e_x
ω_c = ω_r + v_r (k_y e_y + k_θ sin(e_θ))
```

Gains used in all experiments: **k_x = 2.0, k_y = 16.0, k_θ = 8.0**.

- k_θ = 2√k_y gives critical damping of the linearised error dynamics.
- k_x and k_y were chosen by a grid search over 25 combinations: the pair with the smallest
  mean position RMSE that never saturates the wheels.
- Tuning uses seeds 100-102 (S0, S2, S4 on both trajectories), separate from the
  evaluation seeds 0-9, so the test conditions are not used to pick the gains.

Reproduce the tuning and the stand-alone evaluation (run from the repository root; both
scripts need the simulator modules in `sim/`):

```bash
python tune_kanayama.py   # grid search -> results/tuning_kanayama.csv, prints the chosen gains
python run_lyapunov.py    # open loop vs Lyapunov -> results/metrics.csv, results/*.png
```

### 5.3 NMPC

Classes `NMPC` and `NMPCOffsetFree` in `controllers/nmpc.py` (CasADi, multiple shooting).
At every step the controller predicts 1 s ahead, minimises the cost below, applies the first
input and repeats.

```
min  1/2 Σ_{k=0}^{N-1} ( |e_k|²_Q + |G(î) u_k − u_r,k|²_R ) + 1/2 |e_N|²_P
s.t. x_{k+1} = F(x_k, G(î) u_k),   x_0 = measured pose,   |ω_R,k|, |ω_L,k| ≤ ω_max
```

| Item | Value |
|---|---|
| Horizon | N = 10 steps of 0.1 s; re-solved every T_s = 0.02 s |
| Weights | Q = diag(30, 30, 0.3), R = diag(1, 0.1), P = Riccati solution on the circle |
| Solver | SQP with Gauss-Newton Hessian, QPs solved by OSQP, warm start |

- `nmpc` is the nominal controller: it assumes no slip (î = 0).
- `nmpc_of` is an offset-free variant: it estimates the slip ratios from two consecutive
  measured poses and the applied wheel speeds (first-order filter, L = 0.1). The simulator
  never gives it the true slip.
- Tuning uses seeds 100-102 and scenarios S0, S2, S4. Three of the 18 tuning runs touch the
  wheel limit for every candidate, so the rule is: smallest E_p among the weights that touch
  the limit only in those three runs.

```bash
python tune_nmpc.py       # about 5 min -> results/tuning_nmpc.csv
python -m experiments.run_experiments --controllers nmpc nmpc_of --append   # about 6 min
python run_nmpc.py        # residual error, noise and large-offset tests -> results/nmpc_*
python make_dataset.py    # demonstrations for the NN -> data/nmpc_demos.npz
```

`data/nmpc_demos.npz` holds `X_*` (9 inputs: e_x, e_y, e_θ in the robot frame, then v_r, ω_r at
t, t+0.5 s and t+1.0 s) and `Y_*` (v_c, ω_c) for `train` (seeds 1000-1007), `val` (1008-1009) and
`test` (1010-1011). `features()` in `make_dataset.py` builds the same input at run time.

### 5.4 NN controller (behaviour cloning of the NMPC)

Class `NNController` in `controllers/nn.py`. An MLP (9 → 64 → 64 → 64 → 2, tanh, 9,090 parameters)
maps the features of `make_dataset.py` to (v_c, ω_c). Inference needs only NumPy; weights and
normalisation statistics are in `controllers/nn_model.npz`. It never receives the slip ratios.

| Item | Value |
|---|---|
| Data | `data/nmpc_demos.npz`: 38,200 train / 9,550 validation / 9,550 test samples (seeds 1000-1007 / 1008-1009 / 1010-1011) |
| Normalisation | mean and std of the training set, inputs and outputs |
| Loss, optimiser | MSE, Adam (lr 3e-3, cosine decay), batch 256, 200 epochs, best validation epoch |
| Architecture choice | (32,32), (64,64), (64,64,64), 3 seeds each, lowest mean validation loss |

```bash
# training: open MLP_Behavior_Cloning.ipynb (Colab or Jupyter) and run all cells; needs torch
python evaluate_nn.py    # closed loop, large offset and noise tests -> results/nn_*.csv
python -m experiments.run_experiments --controllers nn --append
```

The NN has no hard wheel-speed constraint: far outside the training offsets (±0.2 m) it can
command more than ω_max.

## 6. Team

| Name | NIM | Responsibility |
|---|---|---|
| Abidah Izdihar Dzakkiyah | 13223058 | Modelling & simulator |
| Faris Riza Maulana | 13223079 | Lyapunov controller |
| Muhammad Ihsan | 13223020 | NMPC |
| Kyla Asha Mulani | 13223038 | NN controller |
| Nabila Luna Pramudita Rashad | 13223059 | Experiments & evaluation |
