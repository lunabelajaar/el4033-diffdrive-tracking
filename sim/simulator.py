"""Simulator bersama. Semua kontroler dijalankan lewat simulate().

Kontroler = objek dengan method:
    compute(t, pose, traj) -> (v_c, w_c)
        pose = (x, y, theta) aktual
        traj.ref(t) = (x_r, y_r, theta_r, v_r, w_r)
    reset()   (opsional) dipanggil di awal setiap run
Kontroler TIDAK menerima nilai slip.
"""
from math import cos, sin
from time import perf_counter
import numpy as np
from .params import TS, N_LAPS, OFFSET_XY, OFFSET_TH
from .model import wrap, command_to_wheels, saturate, wheels_to_body, step
from .slip import make_slip


def tracking_error(pose, ref):
    """Error (e_x, e_y, e_theta) dalam kerangka robot."""
    dx, dy = ref[0] - pose[0], ref[1] - pose[1]
    c, s = cos(pose[2]), sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(ref[2] - pose[2])


def simulate(controller, traj, scenario, seed=0, offset=True):
    """Jalankan satu run. Seed yang sama memberi offset dan slip yang sama."""
    duration = N_LAPS * traj.T
    n = int(round(duration / TS))
    off_rng, slip_rng = [np.random.default_rng(s)
                         for s in np.random.SeedSequence(seed).spawn(2)]
    slip = make_slip(scenario, traj.T, duration, slip_rng)

    x, y, th, _, _ = traj.ref(0.0)
    if offset:
        d = off_rng.uniform(-1, 1, 3).tolist()
        x, y, th = x + OFFSET_XY*d[0], y + OFFSET_XY*d[1], wrap(th + OFFSET_TH*d[2])
    pose = (x, y, th)
    if hasattr(controller, "reset"):
        controller.reset()

    rows = []
    for k in range(n):
        t = k * TS
        ref = traj.ref(t)
        e = tracking_error(pose, ref)
        t0 = perf_counter()
        v_c, w_c = controller.compute(t, pose, traj)
        t_comp = perf_counter() - t0
        wR_cmd, wL_cmd = command_to_wheels(v_c, w_c)
        wR, wL = saturate(wR_cmd), saturate(wL_cmd)
        iR, iL = slip(t)
        v, w = wheels_to_body(wR, wL, iR, iL)
        rows.append((t, *pose, *ref, *e, v_c, w_c, wR_cmd, wL_cmd, wR, wL,
                     iR, iL, v, w, t_comp))
        pose = step(pose, v, w, TS)

    names = ("t x y th xr yr thr vr wr ex ey eth v_c w_c wR_cmd wL_cmd "
             "wR wL iR iL v w t_comp").split()
    return dict(zip(names, np.array(rows).T))
