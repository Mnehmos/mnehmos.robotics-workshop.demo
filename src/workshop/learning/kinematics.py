"""Serial-arm kinematics as screw axes, written once for NumPy and JAX.

An arm is a dict of arrays (any leading batch shape): ``axis`` and ``point`` (n, 3) are each
joint's world axis and a point on it at q = 0, ``tool_p`` / ``tool_r`` the gripper pose at
q = 0, ``lo`` / ``hi`` the joint limits, ``mask`` 1 for real joints and 0 for padding, and
``scale`` the length (m) that makes positions dimensionless. ``xp`` is numpy or jax.numpy.
"""

import numpy as np

LIMIT_MARGIN = 0.015  # rad kept from each joint limit, as in the analytic solver
MAX_STEP = 0.12  # rad: largest joint change one policy step may propose, as in that solver


def _axis_rotation(xp, axis, angle):
    x, y, z = axis[..., 0], axis[..., 1], axis[..., 2]
    zero = xp.zeros_like(x)
    k = xp.stack([zero, -z, y, z, zero, -x, -y, x, zero], axis=-1)
    k = k.reshape(*axis.shape[:-1], 3, 3)
    s, c = xp.sin(angle)[..., None, None], xp.cos(angle)[..., None, None]
    return xp.eye(3) + s * k + (1 - c) * (k @ k)


def forward(xp, arm, q):
    """Gripper position and rotation, and every joint's screw as (linear, angular) at the gripper.

    The linear part is the gripper velocity a unit joint rate causes, so a joint-rate vector's
    consequence is exactly the weighted sum of these screws (the geometric Jacobian's columns).
    """
    rotation = xp.broadcast_to(xp.eye(3), (*q.shape[:-1], 3, 3))
    origin = xp.zeros((*q.shape[:-1], 3))
    axes, points = [], []
    for i in range(q.shape[-1]):
        axis, point = arm["axis"][..., i, :], arm["point"][..., i, :]
        axes.append((rotation @ axis[..., None])[..., 0])
        points.append((rotation @ point[..., None])[..., 0] + origin)
        turn = _axis_rotation(xp, axis, q[..., i] * arm["mask"][..., i])
        shift = point - (turn @ point[..., None])[..., 0]
        origin = (rotation @ shift[..., None])[..., 0] + origin
        rotation = rotation @ turn
    position = (rotation @ arm["tool_p"][..., None])[..., 0] + origin
    tool_rotation = rotation @ arm["tool_r"]
    angular = xp.stack(axes, axis=-2) * arm["mask"][..., None]
    linear = xp.cross(angular, position[..., None, :] - xp.stack(points, axis=-2))
    return position, tool_rotation, linear, angular


def rotation_vector(xp, matrix):
    """Axis times angle of a rotation matrix; finite (and differentiable) at 0 and near pi."""
    skew = xp.stack(
        [
            matrix[..., 2, 1] - matrix[..., 1, 2],
            matrix[..., 0, 2] - matrix[..., 2, 0],
            matrix[..., 1, 0] - matrix[..., 0, 1],
        ],
        axis=-1,
    )
    twice_sin = xp.sqrt(xp.sum(skew**2, axis=-1) + 1e-16)
    trace = matrix[..., 0, 0] + matrix[..., 1, 1] + matrix[..., 2, 2]
    angle = xp.arctan2(twice_sin, trace - 1)
    return skew * (angle / twice_sin)[..., None]


def pose_error(xp, position, rotation, goal_p, goal_r):
    """World-frame translation and rotation vector that would carry the gripper to the goal."""
    return goal_p - position, rotation_vector(xp, goal_r @ xp.swapaxes(rotation, -1, -2))


def from_mujoco(model, joints, site_id, base_id=None):
    """Read one arm's screw table from a compiled MuJoCo model (joint angles all zero)."""
    import mujoco

    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    data.qpos[model.jnt_qposadr[joints]] = 0.0
    mujoco.mj_kinematics(model, data)
    base_p = np.zeros(3) if base_id is None else data.xpos[base_id].copy()
    base_r = np.eye(3) if base_id is None else data.xmat[base_id].reshape(3, 3).copy()
    limited = model.jnt_limited[joints].astype(bool)
    limits = np.where(limited[:, None], model.jnt_range[joints], [-np.pi, np.pi])
    point = (data.xanchor[joints] - base_p) @ base_r
    tool_p = base_r.T @ (data.site_xpos[site_id] - base_p)
    chain = np.vstack((point, tool_p))
    return {
        "axis": data.xaxis[joints] @ base_r,
        "point": point,
        "tool_p": tool_p,
        "tool_r": base_r.T @ data.site_xmat[site_id].reshape(3, 3),
        "lo": limits[:, 0].copy(),
        "hi": limits[:, 1].copy(),
        "mask": np.ones(len(joints)),
        "scale": np.array(np.linalg.norm(np.diff(chain, axis=0), axis=1).sum()),
    }
