"""Random-feature neural duration model with a fitted output layer."""

import math

import numpy as np


def speed(i):
    return (1.2, 1.0, 0.85)[i % 3]


def features(base, yaw, i, job):
    values = [(speed(i) - 1) * 4, float("level" in job.tool.id)]
    for point in (job.source, job.goal):
        x, y = point - base[i]
        bearing = math.remainder(math.atan2(y, x) - yaw[i], math.tau)
        values.extend([(math.hypot(x, y) - 0.5) * 5, abs(bearing), bearing])
    return np.array(values)


def hidden(x):
    rng = np.random.default_rng(127)
    return np.tanh(x @ rng.normal(0, 0.42, (8, 24)) + rng.normal(0, 0.3, 24))


def fit(x, y):
    h = hidden(np.array(x))
    return np.linalg.solve(h.T @ h + 0.12 * np.eye(24), h.T @ (np.array(y) - 15))


def predict(x, weights):
    return 15 + hidden(x) @ weights
