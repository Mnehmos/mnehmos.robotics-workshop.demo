"""Robots and goals for training and evaluating arm policies (kinematics only)."""

import math

import numpy as np

from .kinematics import LIMIT_MARGIN, MAX_STEP, forward, from_mujoco, pose_error

HOME = np.array([0.0, -0.45, 0.0, -2.25, 0.0, 1.8, 0.785398])


def tile(arm: dict, count: int) -> dict:
    return {k: np.repeat(np.asarray(v)[None], count, 0) for k, v in arm.items()}


def mount(arm: dict, position, rotation) -> dict:
    """The same arm bolted down somewhere else: its screw table in the new world frame."""
    return arm | {
        "axis": arm["axis"] @ rotation.T,
        "point": arm["point"] @ rotation.T + position,
        "tool_p": rotation @ arm["tool_p"] + position,
        "tool_r": rotation @ arm["tool_r"],
    }


def workshop_arms() -> dict[str, dict]:
    """Both workshop arms in the world frame, arm 2 on its deployed mount."""
    import mujoco

    from workshop.robotics.scene import build_scene
    from workshop.scenes import get_scene

    manifest = get_scene("002")
    model = mujoco.MjModel.from_xml_string(build_scene(manifest=manifest))
    data = mujoco.MjData(model)
    data.qpos[model.jnt_qposadr[model.joint("deploy_hinge").id]] = 0.0
    mujoco.mj_kinematics(model, data)
    arms = {}
    for spec in manifest.arms:
        joints = np.array([model.joint(f"{spec.prefix}joint{i}").id for i in range(1, 8)])
        base = model.body(f"{spec.prefix}link0").id
        table = from_mujoco(model, joints, model.site(f"{spec.prefix}grasp").id, base)
        arms[spec.id] = mount(table, data.xpos[base], data.xmat[base].reshape(3, 3))
    return arms


def least_squares(arm: dict, q, goal_p, goal_r, steps: int):
    """The workshop's analytic solver (damped least squares), batched, from one start each."""
    for _ in range(steps):
        p, r, linear, angular = forward(np, arm, q)
        error_p, error_r = pose_error(np, p, r, goal_p, goal_r)
        jac = np.swapaxes(np.concatenate([linear, 0.4 * angular], -1), -1, -2)
        error = np.concatenate([error_p, 0.4 * error_r], -1)[..., None]
        gram = jac @ np.swapaxes(jac, -1, -2) + 0.0004 * np.eye(6)
        change = (np.swapaxes(jac, -1, -2) @ np.linalg.solve(gram, error))[..., 0]
        peak = np.abs(change).max(-1, keepdims=True)
        change *= np.minimum(1.0, MAX_STEP / np.maximum(peak, 1e-9))
        q = np.clip(q + change, arm["lo"] + LIMIT_MARGIN, arm["hi"] - LIMIT_MARGIN)
    return q


def reached(arm: dict, q, goal_p, goal_r):
    """The adapter's own acceptance test: within 0.4 mm and 3 mrad."""
    p, r, _, _ = forward(np, arm, q)
    error_p, error_r = pose_error(np, p, r, goal_p, goal_r)
    return (np.linalg.norm(error_p, axis=-1) < 0.0004) & (np.linalg.norm(error_r, axis=-1) < 0.003)


def workshop_configurations(arm_id: str, arm: dict, count: int, rng) -> np.ndarray:
    """Reachable joint configurations over the poses workshop skills ask this arm for.

    Four fifths are downward tool poses over the arm's workspace, one fifth the horizontal
    wall-peg approach. The analytic solver is only used to keep the reachable ones.
    """
    from workshop.robotics.adapter import approach_rotation, down_rotation
    from workshop.scenes import get_scene

    spec = next(spec for spec in get_scene("002").arms if spec.id == arm_id)
    low, high = np.array(spec.workspace).T
    kept = []
    while sum(map(len, kept)) < count:
        n = min(4000, count)
        goal_p = rng.uniform(low, high, (n, 3))
        wall = rng.random(n) < 0.2
        yaw = rng.uniform(-math.pi, math.pi, n)
        goal_r = np.stack(
            [(approach_rotation if w else down_rotation)(y) for w, y in zip(wall, yaw)]
        )
        table = tile(arm, n)
        start = HOME + rng.normal(0, 0.5, (n, 7))
        start[:, 0] = rng.uniform(-2.5, 2.5, n)
        start = np.clip(start, arm["lo"] + LIMIT_MARGIN, arm["hi"] - LIMIT_MARGIN)
        q = least_squares(table, start, goal_p, goal_r, 120)
        kept.append(q[reached(table, q, goal_p, goal_r)])
    return np.concatenate(kept)[:count]


def vertical_moves(arm: dict, solved: np.ndarray, rng) -> np.ndarray:
    """(start, goal) joint pairs joined by a straight lift or descent of 5 to 30 cm."""
    table = tile(arm, len(solved))
    goal_p, goal_r, _, _ = forward(np, table, solved)
    height = np.where(goal_p[:, 2] > 0.15, -1, 1) * rng.uniform(0.05, 0.30, len(solved))
    goal_p = goal_p + np.outer(height, [0, 0, 1])
    goal_p[:, 2] = np.maximum(goal_p[:, 2], 0.008)
    moved = least_squares(table, solved, goal_p, goal_r, 60)
    keep = reached(table, moved, goal_p, goal_r)
    return np.stack([solved[keep], moved[keep]])


def _random_rotation(rng, count):
    quat = rng.normal(size=(count, 4))
    w, x, y, z = (quat / np.linalg.norm(quat, axis=1, keepdims=True)).T
    return np.stack(
        [
            1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
            2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
            2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
        ],
        axis=-1,
    ).reshape(count, 3, 3)  # fmt: skip


def fleet_arms(count: int, rng) -> dict:
    """Random 6- and 7-joint arms: link lengths, joint axes, limits, tools, and mounts vary."""
    axis = np.zeros((count, 7, 3))
    point = np.zeros((count, 7, 3))
    along = np.tile([0.0, 0.0, 1.0], (count, 1))
    at = np.zeros((count, 3))
    for i in range(7):
        axis[:, i], point[:, i] = along, at
        # Next axis: usually perpendicular, sometimes parallel (as in the UR family).
        other = np.cross(along, rng.normal(size=(count, 3)))
        other /= np.linalg.norm(other, axis=1, keepdims=True)
        parallel = rng.random(count) < (0.3 if 0 < i < 5 else 0.0)
        reach = rng.uniform(0.0, 0.45, count) * (rng.random(count) < 0.6)
        offset = rng.uniform(-0.15, 0.15, count) * (rng.random(count) < 0.5)
        side = np.cross(along, other)
        long = np.where(parallel[:, None], other, along)
        at = at + reach[:, None] * long + offset[:, None] * side
        along = np.where(parallel[:, None], along, other)
    tool_p = at + rng.uniform(0.05, 0.25, count)[:, None] * along
    half = rng.uniform(1.6, 3.1, (count, 7))
    turns = (rng.random(count) < 0.3)[:, None] & (rng.random((count, 7)) < 0.7)
    half = np.where(turns, rng.uniform(3.1, 6.28, (count, 7)), half)  # multi-turn joints
    centre = rng.uniform(-0.8, 0.8, (count, 7)) * (rng.random((count, 7)) < 0.4)
    mask = np.ones((count, 7))
    mask[rng.random(count) < 0.4, 6] = 0.0
    chain = np.concatenate([point, tool_p[:, None]], 1)
    scale = np.linalg.norm(np.diff(chain, axis=1), axis=-1).sum(1)
    base = _random_rotation(rng, count)
    shift = rng.uniform(-1.5, 1.5, (count, 3))
    return {
        "axis": axis @ np.swapaxes(base, 1, 2),
        "point": point @ np.swapaxes(base, 1, 2) + shift[:, None],
        "tool_p": (base @ tool_p[..., None])[..., 0] + shift,
        "tool_r": base @ _random_rotation(rng, count),
        "lo": centre - half,
        "hi": centre + half,
        "mask": mask,
        "scale": np.maximum(scale, 0.3),
    }
