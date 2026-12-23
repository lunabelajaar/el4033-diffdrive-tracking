"""Turn results/raw/runs.csv (+ time series) into tables and figures for the report and video.

Usage (from the repository root):
    python -m experiments.analyze

Outputs:
    results/tables/summary.csv        mean and std of every metric per controller x trajectory x scenario
    results/tables/summary.md         the same, readable (mean ± std)
    results/tables/table_<metric>.tex LaTeX table (IEEEtran) of one metric, mean ± std
    results/figures/*.pdf / *.png     PDF for the report, PNG for the video
                                      (paths_grid: 2 x 2 paths for the report, closed-loop only, zoomed;
                                       paths_grid_with_open_loop: same with open loop, for the video)
"""
import glob
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from experiments import config  # noqa: E402
from sim.params import TS  # noqa: E402

TABLE_DIR = os.path.join(config.RESULTS_DIR, "tables")
FIG_DIR = os.path.join(config.RESULTS_DIR, "figures")

METRICS = {
    "E_p": ("Position RMSE", "m"),
    "E_th": ("Heading RMSE", "rad"),
    "E_max": ("Max position error", "m"),
    "J_u": ("Control effort", "(rad/s)$^2$"),
    "sat_pct": ("Saturated steps", "%"),
    "t_c_ms": ("Computation time per step", "ms"),
}

# Each controller keeps the same colour in every figure.
CONTROLLER_ORDER = ["lyapunov", "nmpc", "nmpc_of", "nn", "drl", "oracle", "open_loop"]
CONTROLLER_COLORS = {
    "lyapunov": "#257de0", "nmpc": "#f47230", "nn": "#00b894",
    "nmpc_of": "#7e5bd6",
    "drl": "#ee7fac", "oracle": "#f2a600", "open_loop": "#b3b3b3",
}
CONTROLLER_LABELS = {
    "lyapunov": "Lyapunov", "nmpc": "NMPC", "nmpc_of": "NMPC offset-free", "nn": "NN (BC)",
    "drl": "DRL", "oracle": "Oracle", "open_loop": "Open loop",
}
EXTRA_COLORS = ["#008a17", "#7e5bd6", "#c0392b"]

plt.rcParams.update({
    "font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8, "legend.fontsize": 7,
    "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": "#e3e3e3",
    "grid.linewidth": 0.6, "axes.axisbelow": True, "axes.edgecolor": "#9c9c9c",
    "lines.linewidth": 1.4, "savefig.dpi": 300, "pdf.fonttype": 42,
})
COL_W = 3.5  # IEEE single-column width [in]


def ordered(controllers):
    known = [c for c in CONTROLLER_ORDER if c in controllers]
    return known + sorted(c for c in controllers if c not in CONTROLLER_ORDER)


def color(c, others):
    if c in CONTROLLER_COLORS:
        return CONTROLLER_COLORS[c]
    return EXTRA_COLORS[others.index(c) % len(EXTRA_COLORS)]


def label(c):
    return CONTROLLER_LABELS.get(c, c)


# The NN imitates the NMPC, so their lines can coincide: draw the NN dashed on top so
# the NMPC line underneath stays visible.
CONTROLLER_DASHES = {"nn": (0, (3, 2))}


def style(c, others):
    return dict(color=color(c, others), ls=CONTROLLER_DASHES.get(c, "-"))


def save(fig, name):
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(FIG_DIR, f"{name}.{ext}"), bbox_inches="tight")
    plt.close(fig)


# ------------------------------------------------------------------ tables
def make_tables(runs):
    keys = ["controller", "trajectory", "scenario"]
    agg = runs.groupby(keys)[list(METRICS)].agg(["mean", "std"])
    agg.columns = [f"{m}_{s}" for m, s in agg.columns]
    agg["n_runs"] = runs.groupby(keys).size()
    agg["n_failed"] = runs.groupby(keys)["completed"].apply(lambda s: int((~s.astype(bool)).sum()))
    agg = agg.reset_index()
    agg.to_csv(os.path.join(TABLE_DIR, "summary.csv"), index=False, float_format="%.6g")

    with open(os.path.join(TABLE_DIR, "summary.md"), "w") as f:
        for traj in agg.trajectory.unique():
            f.write(f"## {traj}\n\n| controller | scenario | " +
                    " | ".join(f"{METRICS[m][0]} [{METRICS[m][1]}]" for m in METRICS) + " |\n")
            f.write("|---|---|" + "---|" * len(METRICS) + "\n")
            sub = agg[agg.trajectory == traj]
            for c in ordered(sub.controller.unique()):
                for _, r in sub[sub.controller == c].sort_values("scenario").iterrows():
                    cells = [f"{r[m + '_mean']:.4g} ± {r[m + '_std']:.2g}" for m in METRICS]
                    f.write(f"| {label(c)} | {r.scenario} | " + " | ".join(cells) + " |\n")
            f.write("\n")

    for m in ("E_p", "E_th", "E_max", "t_c_ms"):
        write_latex(agg, m)
    return agg


def write_latex(agg, metric):
    """Rows = trajectory/scenario, columns = controllers, best mean per row in bold."""
    name, unit = METRICS[metric]
    ctrls = ordered(agg.controller.unique())
    lines = [r"\begin{table}[t]", r"\centering",
             rf"\caption{{{name} [{unit}], mean $\pm$ std over seeds}}",
             rf"\label{{tab:{metric.lower()}}}",
             r"\begin{tabular}{ll" + "c" * len(ctrls) + "}", r"\hline",
             "Traj. & Scen. & " + " & ".join(label(c) for c in ctrls) + r" \\", r"\hline"]
    for traj in agg.trajectory.unique():
        for scen in sorted(agg.scenario.unique()):
            sub = agg[(agg.trajectory == traj) & (agg.scenario == scen)].set_index("controller")
            if sub.empty:
                continue
            best = sub[f"{metric}_mean"].idxmin()
            cells = []
            for c in ctrls:
                if c not in sub.index:
                    cells.append("--")
                    continue
                s = f"{sub.at[c, metric + '_mean']:.3g} $\\pm$ {sub.at[c, metric + '_std']:.2g}"
                cells.append(rf"\textbf{{{s}}}" if c == best and len(sub) > 1 else s)
            lines.append(f"{traj} & {scen} & " + " & ".join(cells) + r" \\")
        lines.append(r"\hline")
    lines += [r"\end{tabular}", r"\end{table}"]
    with open(os.path.join(TABLE_DIR, f"table_{metric}.tex"), "w") as f:
        f.write("\n".join(lines) + "\n")


# ------------------------------------------------------------------ figures
def fig_metric_bars(agg, metric):
    """Grouped bars: scenario on x, one bar per controller, error bar = std over seeds."""
    name, unit = METRICS[metric]
    trajs = list(agg.trajectory.unique())
    ctrls = ordered(agg.controller.unique())
    others = [c for c in ctrls if c not in CONTROLLER_COLORS]
    scens = sorted(agg.scenario.unique())
    fig, axes = plt.subplots(1, len(trajs), figsize=(COL_W * len(trajs) * 0.85, 2.2),
                             sharey=True, squeeze=False)
    width = 0.8 / len(ctrls)
    for ax, traj in zip(axes[0], trajs):
        for j, c in enumerate(ctrls):
            sub = agg[(agg.trajectory == traj) & (agg.controller == c)].set_index("scenario")
            x = np.arange(len(scens)) + (j - (len(ctrls) - 1) / 2) * width
            mean = [sub.at[s, metric + "_mean"] if s in sub.index else np.nan for s in scens]
            std = [sub.at[s, metric + "_std"] if s in sub.index else np.nan for s in scens]
            ax.bar(x, mean, width * 0.88, yerr=std, color=color(c, others), label=label(c),
                   error_kw={"elinewidth": 0.8, "capsize": 1.5, "ecolor": "#555555"})
        ax.set_xticks(np.arange(len(scens)), scens)
        ax.set_title(traj)
        vals = agg.loc[agg.trajectory == traj, metric + "_mean"]
        vals = vals[vals > 0]
        if len(vals) and vals.max() / vals.min() > 50:   # e.g. open loop vs closed loop
            ax.set_yscale("log")
        ax.grid(axis="x", visible=False)
    axes[0][0].set_ylabel(f"{name} [{unit}]")
    if len(ctrls) > 1:
        # legend above the panels, so it never covers a bar and lists every controller
        handles, labels = axes[0][0].get_legend_handles_labels()
        fig.legend(handles, labels, frameon=False, ncol=len(labels), loc="lower center",
                   bbox_to_anchor=(0.5, 1.0))
    save(fig, f"bars_{metric}")


def fig_compute_time(agg):
    ctrls = ordered(agg.controller.unique())
    others = [c for c in ctrls if c not in CONTROLLER_COLORS]
    per_ctrl = agg.groupby("controller")["t_c_ms_mean"].mean()
    fig, ax = plt.subplots(figsize=(COL_W, 1.9))
    ax.bar(range(len(ctrls)), [per_ctrl[c] for c in ctrls], 0.55,
           color=[color(c, others) for c in ctrls])
    ax.axhline(TS * 1e3, color="#555555", lw=0.9, ls="--")
    ax.text(len(ctrls) - 0.5, TS * 1e3, f"$T_s$ = {TS * 1e3:.0f} ms",
            ha="right", va="bottom", fontsize=7, color="#555555")
    ax.set_xticks(range(len(ctrls)), [label(c) for c in ctrls])
    ax.set_yscale("log")
    ax.set_ylabel("Computation time per step [ms]")
    ax.grid(axis="x", visible=False)
    save(fig, "compute_time")


def load_timeseries():
    data = {}
    for path in glob.glob(os.path.join(config.TIMESERIES_DIR, "*.csv")):
        stem = os.path.basename(path)[:-4]
        ctrl, traj, scen, seed = stem.rsplit("_", 3)
        data[(ctrl, traj, scen, seed)] = pd.read_csv(path)
    return data


def fig_paths_and_errors(ts):
    if not ts:
        return
    seed = f"seed{config.TIMESERIES_SEEDS[0]}"
    ctrls = ordered({k[0] for k in ts})
    others = [c for c in ctrls if c not in CONTROLLER_COLORS]
    for traj in sorted({k[1] for k in ts}):
        for scen in sorted({k[2] for k in ts if k[1] == traj}):
            runs = [(c, ts[(c, traj, scen, seed)]) for c in ctrls if (c, traj, scen, seed) in ts]
            if not runs:
                continue
            ref = runs[0][1]

            # --- path in the plane
            fig, ax = plt.subplots(figsize=(COL_W, 2.6))
            ax.plot(ref.xr, ref.yr, color="#262626", lw=0.9, ls="--", label="Reference", zorder=5)
            for c, df in runs:
                ax.plot(df.x, df.y, **style(c, others), label=label(c))
            ax.set_aspect("equal", adjustable="datalim")
            ax.set_xlabel("x [m]")
            ax.set_ylabel("y [m]")
            ax.set_title(f"{traj}, {scen} ({config.SCENARIO_DESC.get(scen, scen)})")
            ax.legend(frameon=False, loc="best")
            save(fig, f"path_{traj}_{scen}")

            # --- position error over time (open loop left out when there are closed-loop
            #     controllers, otherwise its error hides theirs)
            closed = [(c, df) for c, df in runs if c != "open_loop"]
            err_runs = closed if closed else runs
            fig, ax = plt.subplots(figsize=(COL_W, 1.9))
            slipping = (ref.iR > 0) | (ref.iL > 0)
            if scen == "S3" and slipping.any():
                ax.axvspan(ref.t[slipping].min(), ref.t[slipping].max(), color="#f2f2f2",
                           lw=0, zorder=0, label="Slip active")
            for c, df in err_runs:
                ax.plot(df.t, 100 * np.hypot(df.ex, df.ey), **style(c, others), label=label(c))
            ax.set_xlabel("Time [s]")
            ax.set_ylabel("Position error [cm]")
            ax.set_title(f"{traj}, {scen} ({config.SCENARIO_DESC.get(scen, scen)})")
            ax.legend(frameon=False, loc="upper right")
            save(fig, f"error_{traj}_{scen}")


def fig_paths_grid(ts, scenarios=("S2", "S4"), with_open_loop=False):
    """2 x 2 grid: rows = trajectories, columns = scenarios, seed 0, every controller.

    Without open loop (report version) each panel is zoomed on the reference and has an
    inset around the point where the closed-loop controllers deviate most, so differences
    of a few cm stay visible. With open loop (video version) the axes cover its whole drift.
    """
    if not ts:
        return
    seed = f"seed{config.TIMESERIES_SEEDS[0]}"
    trajs = sorted({k[1] for k in ts})
    ctrls = ordered({k[0] for k in ts})
    if not with_open_loop:
        ctrls = [c for c in ctrls if c != "open_loop"] or ctrls
    others = [c for c in ctrls if c not in CONTROLLER_COLORS]
    fig, axes = plt.subplots(len(trajs), len(scenarios), figsize=(COL_W, 1.55 * len(trajs) + 0.35),
                             squeeze=False, layout="constrained")
    for i, traj in enumerate(trajs):
        for j, scen in enumerate(scenarios):
            ax = axes[i][j]
            runs = [(c, ts[(c, traj, scen, seed)]) for c in ctrls if (c, traj, scen, seed) in ts]
            if not runs:
                ax.set_visible(False)
                continue
            ref = runs[0][1]
            ax.plot(ref.xr, ref.yr, color="#262626", lw=0.8, ls="--", label="Reference", zorder=5)
            for c, df in runs:
                ax.plot(df.x, df.y, **style(c, others), lw=1.1, label=label(c))
            ax.set_aspect("equal", adjustable="datalim" if with_open_loop else "box")
            ax.set_title(f"{traj}, {scen} ({config.SCENARIO_DESC.get(scen, scen)})", fontsize=7)
            ax.tick_params(labelsize=6)
            if i == len(trajs) - 1:
                ax.set_xlabel("x [m]", fontsize=7)
            if j == 0:
                ax.set_ylabel("y [m]", fontsize=7)
            if with_open_loop:
                continue
            # zoom on the reference; extra height on flat paths leaves room for the inset
            xr0, xr1, yr0, yr1 = ref.xr.min(), ref.xr.max(), ref.yr.min(), ref.yr.max()
            mx = 0.25
            my = max(0.25, 0.5 * ((xr1 - xr0) - (yr1 - yr0)))
            ax.set_xlim(xr0 - mx, xr1 + mx)
            ax.set_ylim(yr0 - my, yr1 + my)
            # inset around the largest closed-loop deviation in the second lap
            half = len(ref) // 2
            err = np.max([np.hypot(df.ex, df.ey).to_numpy()[half:] for _, df in runs], axis=0)
            k = half + int(np.argmax(err))
            w = max(0.06, 2.5 * float(err.max()))
            cx, cy = float(ref.xr.iloc[k]), float(ref.yr.iloc[k])
            # put the inset where it covers the fewest path points
            (x0, x1), (y0, y1) = ax.get_xlim(), ax.get_ylim()
            px = np.concatenate([ref.xr.to_numpy()] + [df.x.to_numpy() for _, df in runs])
            py = np.concatenate([ref.yr.to_numpy()] + [df.y.to_numpy() for _, df in runs])
            size = 0.36
            cands = [(0.62, 0.62), (0.02, 0.62), (0.62, 0.02), (0.02, 0.02), (0.32, 0.32), (0.32, 0.62), (0.32, 0.02)]

            def covered(pos):
                lx, ly = x0 + pos[0] * (x1 - x0), y0 + pos[1] * (y1 - y0)
                hx, hy = lx + size * (x1 - x0), ly + size * (y1 - y0)
                return np.count_nonzero((px > lx) & (px < hx) & (py > ly) & (py < hy))

            pos = min(cands, key=covered)
            ins = ax.inset_axes([pos[0], pos[1], size, size])
            ins.plot(ref.xr, ref.yr, color="#262626", lw=0.8, ls="--", zorder=5)
            for c, df in runs:
                ins.plot(df.x, df.y, **style(c, others), lw=1.1)
            ins.set_xlim(cx - w, cx + w)
            ins.set_ylim(cy - w, cy + w)
            ins.set_aspect("equal")
            ins.set_xticks([])
            ins.set_yticks([])
            ins.grid(False)
            for sp in ins.spines.values():
                sp.set_visible(True)
                sp.set_color("#9c9c9c")
                sp.set_linewidth(0.6)
            ins.text(0.04, 0.04, f"{200 * w:.0f} cm", transform=ins.transAxes, fontsize=5, color="#555555",
                     zorder=10, bbox=dict(facecolor="white", edgecolor="none", pad=0.8, alpha=0.9))
            ax.indicate_inset([cx - w, cy - w, 2 * w, 2 * w], edgecolor="#9c9c9c", lw=0.6)
    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="outside upper center", ncol=len(labels), frameon=False, fontsize=6.5)
    save(fig, "paths_grid_with_open_loop" if with_open_loop else "paths_grid")


def main():
    os.makedirs(TABLE_DIR, exist_ok=True)
    os.makedirs(FIG_DIR, exist_ok=True)
    runs = pd.read_csv(config.RAW_RUNS_CSV)
    if (~runs.completed.astype(bool)).any():
        print(f"WARNING: {int((~runs.completed.astype(bool)).sum())} runs diverged (completed = False)")
    agg = make_tables(runs)
    for m in ("E_p", "E_th", "E_max", "J_u", "sat_pct"):
        fig_metric_bars(agg, m)
    fig_compute_time(agg)
    ts = load_timeseries()
    fig_paths_and_errors(ts)
    fig_paths_grid(ts)
    fig_paths_grid(ts, with_open_loop=True)
    print(f"tables -> {TABLE_DIR}\nfigures -> {FIG_DIR}")


if __name__ == "__main__":
    main()
