"""Kontroler deep learning: MLP hasil behaviour cloning NMPC.

Input (9) sama dengan features() di make_dataset.py, output (2) = v_c, w_c.
Inference hanya memakai NumPy (tanpa PyTorch). Bobot dan parameter normalisasi ada di
nn_model.npz (dibuat oleh MLP_Behavior_Cloning.ipynb). Kontroler tidak menerima nilai slip.
"""
from pathlib import Path

import numpy as np

from make_dataset import features


class NNController:
    name = "NN (BC)"

    def __init__(self, path=Path(__file__).with_name("nn_model.npz")):
        m = np.load(path)
        self.x_mean, self.x_std = m["x_mean"], m["x_std"]
        self.y_mean, self.y_std = m["y_mean"], m["y_std"]
        self.layers = [(m[f"W{i}"], m[f"b{i}"]) for i in range(int(m["n_layers"]))]

    def predict(self, X):
        """X (..., 9) -> (..., 2) dalam satuan asli (m/s, rad/s)."""
        h = (np.asarray(X, float) - self.x_mean) / self.x_std
        for W, b in self.layers[:-1]:
            h = np.tanh(h @ W.T + b)
        W, b = self.layers[-1]
        return (h @ W.T + b) * self.y_std + self.y_mean

    def compute(self, t, pose, traj):
        v_c, w_c = self.predict(features(t, pose, traj))
        return float(v_c), float(w_c)
