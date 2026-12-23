"""Generator trajektori referensi (Bagian 5 draft).

traj.ref(t) -> (x_r, y_r, theta_r, v_r, w_r)
Bisa dipanggil untuk t di masa depan, misalnya untuk horizon NMPC.
"""
from math import sin, cos, atan2, hypot, pi


class _Trajectory:
    def ref(self, t):
        x, y, dx, dy, ddx, ddy = self._derivatives(t)
        v = hypot(dx, dy)
        return x, y, atan2(dy, dx), v, (dx * ddy - dy * ddx) / v**2


class Circle(_Trajectory):
    name = "circle"

    def __init__(self, R=1.0, W=0.30):
        self.R, self.W, self.T = R, W, 2 * pi / W

    def _derivatives(self, t):
        R, W = self.R, self.W
        s, c = sin(W * t), cos(W * t)
        return R*s, R*(1 - c), R*W*c, R*W*s, -R*W*W*s, R*W*W*c


class FigureEight(_Trajectory):
    name = "figure8"

    def __init__(self, A=1.5, B=0.75, W=0.20):
        self.A, self.B, self.W, self.T = A, B, W, 2 * pi / W

    def _derivatives(self, t):
        A, B, W = self.A, self.B, self.W
        s, c, s2, c2 = sin(W*t), cos(W*t), sin(2*W*t), cos(2*W*t)
        return A*s, B*s2, A*W*c, 2*B*W*c2, -A*W*W*s, -4*B*W*W*s2


TRAJECTORIES = {"circle": Circle, "figure8": FigureEight}
