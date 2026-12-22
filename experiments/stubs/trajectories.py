"""TEMPORARY reference trajectories (Section 5 of the modelling draft).

Interface: ref(t) -> [x_r, y_r, theta_r, v_r, omega_r]
"""
import math


def make_reference(spec):
    """Return ref(t) for a trajectory spec from config.TRAJECTORIES."""
    if spec["type"] == "circle":
        R, W = spec["R"], spec["Omega"]

        def derivs(t):
            x, y = R * math.sin(W * t), R * (1 - math.cos(W * t))
            xd, yd = R * W * math.cos(W * t), R * W * math.sin(W * t)
            xdd, ydd = -R * W * W * math.sin(W * t), R * W * W * math.cos(W * t)
            return x, y, xd, yd, xdd, ydd

    elif spec["type"] == "figure8":
        A, B, W = spec["A"], spec["B"], spec["Omega"]

        def derivs(t):
            x, y = A * math.sin(W * t), B * math.sin(2 * W * t)
            xd, yd = A * W * math.cos(W * t), 2 * B * W * math.cos(2 * W * t)
            xdd, ydd = -A * W * W * math.sin(W * t), -4 * B * W * W * math.sin(2 * W * t)
            return x, y, xd, yd, xdd, ydd

    else:
        raise ValueError(f"unknown trajectory type {spec['type']!r}")

    def ref(t):
        x, y, xd, yd, xdd, ydd = derivs(t)
        v = math.hypot(xd, yd)
        theta = math.atan2(yd, xd)
        omega = (xd * ydd - yd * xdd) / (xd * xd + yd * yd)
        return [x, y, theta, v, omega]

    return ref
