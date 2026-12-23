"""Jalankan: python -m tests.test_sim"""
from math import pi, hypot, cos, sin
import numpy as np
from sim.model import command_to_wheels, wheels_to_body
from sim.trajectories import Circle, FigureEight
from sim.simulator import simulate
from controllers.kanayama import Kanayama, OpenLoop


def test_table_section4():
    for iR, iL, v, w in [(.1, .1, .270, .270), (.1, 0, .283, .185), (.2, 0, .266, .070)]:
        a = wheels_to_body(*command_to_wheels(.3, .3), iR, iL)
        assert abs(a[0] - v) < 6e-4 and abs(a[1] - w) < 6e-4


def test_reference_matches_numeric_derivative():
    h = 1e-5
    for tr in (Circle(), FigureEight()):
        for t in np.linspace(.1, tr.T, 50):
            p, q, r = tr.ref(t - h), tr.ref(t + h), tr.ref(t)
            assert abs((q[0]-p[0])/(2*h) - r[3]*cos(r[2])) < 1e-6
            assert abs((q[1]-p[1])/(2*h) - r[3]*sin(r[2])) < 1e-6
            assert abs(((q[2]-p[2]+pi) % (2*pi) - pi)/(2*h) - r[4]) < 1e-5


def test_open_loop_without_slip_follows_reference():
    for tr in (Circle(), FigureEight()):
        log = simulate(OpenLoop(), tr, "S0", offset=False)
        assert np.hypot(log["ex"], log["ey"]).max() < 0.01


def test_seed_reproducible():
    a, b, c = [simulate(Kanayama(), Circle(), "S4", s) for s in (3, 3, 4)]
    assert np.array_equal(a["x"], b["x"]) and not np.array_equal(a["x"], c["x"])


def test_kanayama_converges_and_V_decreases():
    c = Kanayama()
    for tr in (Circle(), FigureEight()):
        for s in range(10):
            L = simulate(c, tr, "S0", s)
            V = .5*(L["ex"]**2 + L["ey"]**2) + (1 - np.cos(L["eth"]))/c.ky
            assert hypot(L["ex"][-1], L["ey"][-1]) < 5e-3
            assert np.diff(V).max() < 1e-5 


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f(); print("OK ", n)
