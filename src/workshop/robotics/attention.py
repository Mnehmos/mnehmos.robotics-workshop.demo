"""Spatial joint weighting for the workshop's constrained six-axis IK."""

import numpy as np

CONTROLLERS = ("baseline", "attention")
# Frozen logit coefficients fitted on 6,000 planar demonstrations (seed 42).
_LEVER = 0.008270
_PROXIMAL = -1.610726
_REACH_M = 0.95


def attention_step(jac: np.ndarray, error: np.ndarray) -> np.ndarray:
    """Weighted damped least squares. Use only translation for lever features."""
    lever_sq = np.sum(jac[:3] ** 2, axis=0) / _REACH_M**2
    proximal = np.linspace(1.0, 0.0, jac.shape[1])
    weights = np.exp(_LEVER * lever_sq + _PROXIMAL * proximal)
    weights /= weights.mean()
    weighted = jac * weights
    return weighted.T @ np.linalg.solve(weighted @ jac.T + np.eye(6) * 0.0004, error)
