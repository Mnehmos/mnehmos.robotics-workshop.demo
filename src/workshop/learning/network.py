"""The arm policy networks, written once for NumPy (runtime) and JAX (training).

``screw`` is a small transformer over joint tokens in which geometry enters the computation
itself: joints exchange *screws* (the rigid-body motion each joint causes), and every score,
message, and output is built from inner products that do not depend on how the robot is
mounted. In the form y_i = sum_j a_ij T_ij v_j, the transport T_ij is applied by expressing
every screw at one shared point (the gripper) before the sum.

``token`` is the control: the same transformer, given exactly the same screws and goal error
as ordinary input numbers. ``mlp`` is a large flat network on the same inputs.

All three share the same goal-error scaling and output step limit, so differences between them
are differences in how geometry is used.
"""

import numpy as np

from .kinematics import LIMIT_MARGIN, MAX_STEP, forward, pose_error

HEADS = 4
SCALARS = 8


def init(kind: str, seed: int, width: int, layers: int, joints: int = 7) -> dict:
    rng = np.random.default_rng(seed)

    def dense(name, inputs, outputs, gain=1.0):
        params[f"{name}.w"] = rng.normal(0, gain / np.sqrt(inputs), (inputs, outputs))
        params[f"{name}.b"] = np.zeros(outputs)

    params: dict[str, np.ndarray] = {}
    if kind == "mlp":
        sizes = [joints * (SCALARS + 6) + 6, *[width] * layers]
        for i, (a, b) in enumerate(zip(sizes, sizes[1:])):
            dense(f"l{i}", a, b)
        dense("out", width, joints, 0.1)
        return params
    dense("embed", SCALARS + (4 if kind == "screw" else 12), width)
    for k in range(layers):
        for name in ("q", "k", "v"):
            dense(f"l{k}.{name}", width, width)
        params[f"l{k}.pair"] = np.zeros((6 if kind == "screw" else 2, HEADS))
        if kind == "screw":
            dense(f"l{k}.rate", width, HEADS, 0.3)
            dense(f"l{k}.mix", width + 4 * HEADS, width)
        else:
            dense(f"l{k}.mix", width, width)
        dense(f"l{k}.ff", width, width)
    dense("out", width, 4 * HEADS + 5 if kind == "screw" else 1, 0.1)
    return params


def count(params: dict) -> int:
    return int(sum(np.size(value) for value in params.values()))


def _dense(params, name, x):
    return x @ params[f"{name}.w"] + params[f"{name}.b"]


def _dot(xp, a, b):
    return xp.sum(a * b, axis=-1)


def step(xp, params: dict, arm: dict, q, goal_p, goal_r):
    """One policy decision: the joint change to make now, at most ``MAX_STEP`` rad per joint."""
    kind = "mlp" if "l0.q.w" not in params else "screw" if "l0.rate.w" in params else "token"
    position, rotation, linear, angular = forward(xp, arm, q)
    error_p, error_r = pose_error(xp, position, rotation, goal_p, goal_r)
    scale = arm["scale"][..., None]
    error_p = error_p / scale
    linear = linear / scale[..., None]
    size_p = xp.sqrt(_dot(xp, error_p, error_p) + 1e-16)
    size_r = xp.sqrt(_dot(xp, error_r, error_r) + 1e-16)
    size = xp.sqrt(size_p**2 + size_r**2)
    unit_p, unit_r = error_p / size[..., None], error_r / size[..., None]

    mask = arm["mask"]
    low, high = q - arm["lo"] - LIMIT_MARGIN, arm["hi"] - LIMIT_MARGIN - q
    joints = q.shape[-1]
    order = xp.broadcast_to(xp.arange(joints) / joints, q.shape)

    def everywhere(value):
        return xp.broadcast_to(value[..., None], q.shape)

    scalars = xp.stack(
        [
            low / 3,
            high / 3,
            xp.exp(-8 * low),
            xp.exp(-8 * high),
            order,
            everywhere(xp.log(size + 1e-6) / 5),
            everywhere(size_p / size),
            xp.sqrt(_dot(xp, linear, linear) + 1e-12),
        ],
        axis=-1,
    )
    goal = xp.concatenate([unit_p, unit_r], axis=-1)
    if kind == "mlp":
        flat = xp.concatenate([scalars, linear, angular], axis=-1) * mask[..., None]
        x = xp.concatenate([flat.reshape(*q.shape[:-1], -1), goal], axis=-1)
        i = 0
        while f"l{i}.w" in params:
            y = xp.tanh(_dense(params, f"l{i}", x))
            x = y if i == 0 else x + y
            i += 1
        raw = _dense(params, "out", x)
    else:
        raw = _tokens(xp, params, kind, scalars, linear, angular, unit_p, unit_r, goal, mask)
    change = raw * size[..., None] * mask
    peak = xp.max(xp.abs(change), axis=-1, keepdims=True)
    return change * xp.minimum(1.0, MAX_STEP / xp.maximum(peak, 1e-9)), size_p, size_r


def _tokens(xp, params, kind, scalars, linear, angular, unit_p, unit_r, goal, mask):
    joints = scalars.shape[-2]
    pushes = [
        _dot(xp, linear, unit_p[..., None, :]),
        _dot(xp, angular, unit_r[..., None, :]),
        _dot(xp, linear, unit_r[..., None, :]),
        _dot(xp, angular, unit_p[..., None, :]),
    ]
    index = np.arange(joints)
    chain = np.stack([index[:, None] < index, index[:, None] > index], axis=-1).astype(np.float32)
    shape = (*scalars.shape[:-1], joints)
    chain = xp.broadcast_to(xp.asarray(chain), (*shape, 2))
    if kind == "screw":
        inputs = xp.concatenate([scalars, xp.stack(pushes, axis=-1)], axis=-1)
        flip = xp.swapaxes
        pairs = xp.stack(
            [
                linear @ flip(linear, -1, -2),
                angular @ flip(angular, -1, -2),
                linear @ flip(angular, -1, -2),
                angular @ flip(linear, -1, -2),
            ],
            axis=-1,
        )
        pairs = xp.concatenate([pairs, chain], axis=-1)
    else:
        spread = xp.broadcast_to(goal[..., None, :], (*scalars.shape[:-1], 6))
        inputs = xp.concatenate([scalars, linear, angular, spread], axis=-1)
        pairs = chain
    h = xp.tanh(_dense(params, "embed", inputs))
    block = (1 - mask[..., None, None, :]) * -1e9
    k = 0
    while f"l{k}.q.w" in params:

        def heads(name):
            x = _dense(params, f"l{k}.{name}", h)
            return xp.swapaxes(x.reshape(*x.shape[:-1], HEADS, -1), -2, -3)

        query, key, value = heads("q"), heads("k"), heads("v")
        score = query @ xp.swapaxes(key, -1, -2) / np.sqrt(query.shape[-1])
        score = score + xp.moveaxis(pairs @ params[f"l{k}.pair"], -1, -3) + block
        score = score - xp.max(score, axis=-1, keepdims=True)
        weight = xp.exp(score)
        weight = weight / xp.sum(weight, axis=-1, keepdims=True)
        message = xp.swapaxes(weight @ value, -2, -3).reshape(h.shape)
        if kind == "screw":
            # Each joint proposes a rate per head; attention sums the screws those rates cause,
            # and each joint then feels that predicted motion through its own screw.
            rate = xp.swapaxes(_dense(params, f"l{k}.rate", h), -1, -2)[..., None]
            sent = weight * float(joints)
            moved = sent @ (rate * linear[..., None, :, :])
            turned = sent @ (rate * angular[..., None, :, :])
            felt = [
                _dot(xp, moved, linear[..., None, :, :]),
                _dot(xp, turned, angular[..., None, :, :]),
                _dot(xp, moved, unit_p[..., None, None, :]),
                _dot(xp, turned, unit_r[..., None, None, :]),
            ]
            felt = xp.swapaxes(xp.concatenate(felt, axis=-2), -1, -2)
            message = xp.concatenate([message, felt], axis=-1)
        h = h + xp.tanh(_dense(params, f"l{k}.mix", message))
        h = h + xp.tanh(_dense(params, f"l{k}.ff", h))
        k += 1
    out = _dense(params, "out", h)
    if kind == "token":
        return out[..., 0]
    basis = xp.concatenate([felt, xp.stack(pushes, axis=-1)], axis=-1)
    return _dot(xp, out[..., :-1], basis) + out[..., -1]


def advance(xp, params, arm, q, goal_p, goal_r):
    """Apply one decision inside the joint limits; also return the error before it."""
    change, size_p, size_r = step(xp, params, arm, q, goal_p, goal_r)
    q = xp.clip(q + change, arm["lo"] + LIMIT_MARGIN, arm["hi"] - LIMIT_MARGIN)
    return q, size_p * arm["scale"], size_r


def save(path, params: dict, **meta) -> None:
    arrays = {key: np.asarray(value, dtype=np.float32) for key, value in params.items()}
    np.savez(path, **arrays, **{f"meta.{key}": np.array(value) for key, value in meta.items()})


def load(path) -> tuple[dict, dict]:
    with np.load(path, allow_pickle=False) as archive:
        params = {k: archive[k].astype(np.float64) for k in archive if not k.startswith("meta.")}
        meta = {k[5:]: archive[k].item() for k in archive if k.startswith("meta.")}
    return params, meta
