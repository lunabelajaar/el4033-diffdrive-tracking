"""Kontroler klasik 1: Kanayama dkk. (1990), berbasis fungsi Lyapunov.

v_c = v_r cos(e_th) + kx e_x
w_c = w_r + v_r (ky e_y + kth sin(e_th))
"""
from math import cos, sin
from sim.simulator import tracking_error


class Kanayama:
    name = "Lyapunov"

    def __init__(self, kx=2.0, ky=16.0, kth=8.0):
        self.kx, self.ky, self.kth = kx, ky, kth

    def compute(self, t, pose, traj):
        ref = traj.ref(t)
        ex, ey, eth = tracking_error(pose, ref)
        v_r, w_r = ref[3], ref[4]
        return (v_r * cos(eth) + self.kx * ex,
                w_r + v_r * (self.ky * ey + self.kth * sin(eth)))


class OpenLoop:
    """Pembanding: hanya mengirim v_r dan w_r, tanpa koreksi."""
    name = "Open loop"

    def compute(self, t, pose, traj):
        return traj.ref(t)[3:]
