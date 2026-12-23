"""Skenario slip S0-S4 (Bagian 7 draft). slip(t) -> (i_R, i_L)."""
import numpy as np

SCENARIOS = ["S0", "S1", "S2", "S3", "S4"]


def make_slip(scenario, T, duration, rng):
    if scenario == "S0":                      # tanpa slip
        return lambda t: (0.0, 0.0)
    if scenario == "S1":                      # slip sama
        return lambda t: (0.10, 0.10)
    if scenario == "S2":                      # slip tidak sama
        return lambda t: (0.20, 0.0)
    if scenario == "S3":                      # area licin, putaran pertama saja
        return lambda t: (0.20, 0.0) if T / 3 <= t <= 2 * T / 3 else (0.0, 0.0)
    if scenario == "S4":                      # acak, nilai baru tiap 1 s
        table = rng.uniform(0, 0.30, size=(int(duration) + 2, 2)).tolist()
        return lambda t: tuple(table[int(t + 1e-9)])
    raise ValueError(f"Skenario tidak dikenal: {scenario}")
