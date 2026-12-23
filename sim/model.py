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
    """Satu langkah model unicycle: solusi eksak untuk v dan w konstan selama dt."""
    x, y, th = pose
    h = w * dt / 2                                  # setengah sudut belok
    d = v * dt * (sin(h) / h if abs(h) > 1e-9 else 1.0)   # panjang tali busur
    return x + d * cos(th + h), y + d * sin(th + h), wrap(th + 2 * h)
