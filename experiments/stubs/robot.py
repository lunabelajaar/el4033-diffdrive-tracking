"""TEMPORARY differential-drive simulator with longitudinal wheel slip
(Sections 2-3 of the modelling draft).

Interface: sim = Robot(robot_params, scenario, seed, T)
           state_next = sim.step(state, u, dt)      # state = [x, y, theta], u = [v_c, omega_c]
After each step, sim.last holds the wheel commands and slip used, for the metrics.
"""
import math

import numpy as np


class Robot:
    def __init__(self, robot_params, scenario, seed, T):
        self.r = robot_params["r"]
        self.b = robot_params["b"]
        self.omega_max = robot_params["omega_max"]
        self.scenario = scenario
        self.T = T                      # trajectory period, used by the slip patch (S3)
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self._random_slip = None
        self._random_until = -1.0
        self.last = {}

    # ---------------------------------------------------------------- slip
    def slip(self, t):
        sc = self.scenario
        if sc["kind"] == "constant":
            return sc["i_R"], sc["i_L"]
        if sc["kind"] == "patch":
            inside = sc["t_start_frac"] * self.T <= t <= sc["t_end_frac"] * self.T
            return (sc["i_R"], sc["i_L"]) if inside else (0.0, 0.0)
        if sc["kind"] == "random":
            if t >= self._random_until:
                self._random_slip = tuple(self.rng.uniform(0.0, sc["i_max"], size=2))
                self._random_until = (math.floor(t / sc["hold_time"]) + 1) * sc["hold_time"]
            return self._random_slip
        raise ValueError(f"unknown scenario kind {sc['kind']!r}")

    # ---------------------------------------------------------------- dynamics
    def step(self, state, u, dt):
        v_c, w_c = float(u[0]), float(u[1])
        # commanded wheel speeds, then actuator saturation
        wR_cmd = (v_c + self.b * w_c / 2) / self.r
        wL_cmd = (v_c - self.b * w_c / 2) / self.r
        wR = float(np.clip(wR_cmd, -self.omega_max, self.omega_max))
        wL = float(np.clip(wL_cmd, -self.omega_max, self.omega_max))
        i_R, i_L = self.slip(self.t)
        # effective body velocities with slip
        v = self.r * (wR * (1 - i_R) + wL * (1 - i_L)) / 2
        w = self.r * (wR * (1 - i_R) - wL * (1 - i_L)) / self.b

        # exact integration of the unicycle for constant (v, w) over dt
        x, y, th = state
        if abs(w) < 1e-9:
            x += v * dt * math.cos(th)
            y += v * dt * math.sin(th)
        else:
            x += v / w * (math.sin(th + w * dt) - math.sin(th))
            y -= v / w * (math.cos(th + w * dt) - math.cos(th))
        th = math.atan2(math.sin(th + w * dt), math.cos(th + w * dt))

        self.last = {"wR_cmd": wR_cmd, "wL_cmd": wL_cmd, "wR": wR, "wL": wL,
                     "i_R": i_R, "i_L": i_L}
        self.t += dt
        return [x, y, th]
