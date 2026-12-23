"""Metrik evaluasi (Bagian 6 draft)."""
import numpy as np
from .params import W_MAX


def compute_metrics(log):
    d2 = log["ex"]**2 + log["ey"]**2
    sat = (np.abs(log["wR_cmd"]) > W_MAX) | (np.abs(log["wL_cmd"]) > W_MAX)
    return {
        "E_p": float(np.sqrt(d2.mean())),                    # RMSE posisi [m]
        "E_th": float(np.sqrt((log["eth"]**2).mean())),      # RMSE arah [rad]
        "E_max": float(np.sqrt(d2.max())),                   # error maksimum [m]
        "J_u": float((log["wR"]**2 + log["wL"]**2).mean()),  # control effort
        "sat_pct": float(100 * sat.mean()),                  # saturasi roda [%]
        "t_c_ms": float(1e3 * log["t_comp"].mean()),         # waktu komputasi rata-rata [ms]
        "t_c_max_ms": float(1e3 * log["t_comp"].max()),      # waktu komputasi maksimum [ms]
    }
