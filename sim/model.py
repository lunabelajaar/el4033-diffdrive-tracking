"""Model kinematik robot + wheel slip (Bagian 2 dan 3 draft)."""
from math import cos, sin, pi
from .params import R_WHEEL, B, W_MAX


def wrap(a):
    """Bungkus sudut ke [-pi, pi)."""
    return (a + pi) % (2 * pi) - pi


def command_to_wheels(v_c, w_c):
    """(v_c, w_c) -> kecepatan roda kanan dan kiri [rad/s], belum dibatasi."""
    return (v_c + B * w_c / 2) / R_WHEEL, (v_c - B * w_c / 2) / R_WHEEL


def saturate(w_wheel):
    return max(-W_MAX, min(W_MAX, w_wheel))


def wheels_to_body(wR, wL, iR=0.0, iL=0.0):
    """Kecepatan roda + slip -> (v, w) robot yang sebenarnya."""
    vR = R_WHEEL * wR * (1 - iR)
    vL = R_WHEEL * wL * (1 - iL)
    return (vR + vL) / 2, (vR - vL) / B


def step(pose, v, w, dt):
    """Satu langkah model unicycle dengan RK4 (v dan w konstan selama dt)."""
    x, y, th = pose
    a, m, e = th, th + w * dt / 2, th + w * dt
    x += v * dt / 6 * (cos(a) + 4 * cos(m) + cos(e))
    y += v * dt / 6 * (sin(a) + 4 * sin(m) + sin(e))
    return x, y, wrap(e)
