"""Train an arm policy by differentiating its own closed-loop rollouts through kinematics.

No demonstrations and no expert: the loss is the pose error the policy leaves behind. Needs
the ``train`` extra (JAX, CPU is enough): ``uv run --extra train python
scripts/train_arm_policy.py --kind screw --arms both --output artifacts/policy.npz``.

``--arms`` picks the training robots: ``arm1`` or ``arm2`` (one network per workshop arm),
``both`` (one shared network), or ``fleet`` (thousands of procedurally generated 6- and
7-joint arms, with the workshop's Panda never shown), or ``all`` (fleet and workshop).
"""

import argparse
import json
import sys
import time
from functools import partial
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import jax
import jax.numpy as jnp
import numpy as np

from workshop.learning import network
from workshop.learning.goals import (
    fleet_arms,
    tile,
    vertical_moves,
    workshop_arms,
    workshop_configurations,
)
from workshop.learning.kinematics import LIMIT_MARGIN, forward

SIZES = {"screw": (32, 3), "token": (36, 3), "mlp": (512, 3)}


def make_batches(arms: str, rng: np.random.Generator, vertical: bool = False):
    """A function returning (arm tables, start joints, goal joints) for a batch size.

    ``vertical`` makes half the workshop goals a straight lift or descent from the start, the
    motion every pick and place depends on.
    """
    sources, lifts = [], []
    if arms != "fleet":
        tables = workshop_arms()
        for arm_id in ("arm1", "arm2") if arms in ("both", "all") else (arms,):
            solved = workshop_configurations(arm_id, tables[arm_id], 8000, rng)
            sources.append((tile(tables[arm_id], 1), solved))
            lifts.append(vertical_moves(tables[arm_id], solved, rng) if vertical else None)
    fleet = fleet_arms(8192, rng) if arms in ("fleet", "all") else None

    def batch(size: int):
        parts = []
        shares = len(sources) + (len(sources) or 1) * (fleet is not None)
        for (table, solved), moves in zip(sources, lifts):
            n = size // shares
            start, goal = solved[rng.integers(0, len(solved), (2, n))]
            if moves is not None:
                straight = rng.random(n) < 0.5
                pairs = moves[:, rng.integers(0, moves.shape[1], n)]
                start, goal = np.where(straight[:, None], pairs, (start, goal))
            parts.append(({k: np.repeat(v, n, 0) for k, v in table.items()}, start, goal))
        if fleet is not None:
            n = size - sum(len(part[1]) for part in parts)
            pick = rng.integers(0, len(fleet["scale"]), n)
            table = {k: v[pick] for k, v in fleet.items()}
            low, high = table["lo"] + LIMIT_MARGIN, table["hi"] - LIMIT_MARGIN
            start, goal = low + (high - low) * rng.random((2, n, 7))
            parts.append((table, start, goal))
        table = {k: np.concatenate([part[0][k] for part in parts]) for k in parts[0][0]}
        start = np.concatenate([part[1] for part in parts])
        goal = np.concatenate([part[2] for part in parts])
        # Half the starts are near the goal at every scale from 0.1 mrad to 1 rad, so the
        # final sub-millimetre approach is trained as much as the long transfer.
        near = rng.random(len(goal)) < 0.5
        spread = 10 ** rng.uniform(-4, 0, (len(goal), 1)) * rng.normal(size=goal.shape)
        start = np.where(near[:, None], goal + spread, start)
        start = np.clip(start, table["lo"] + LIMIT_MARGIN, table["hi"] - LIMIT_MARGIN)
        return jax.tree.map(lambda x: jnp.asarray(x, jnp.float32), (table, start, goal))

    return batch


def loss(params, arm, start, goal, horizon, travel):
    goal_p, goal_r, _, _ = forward(jnp, arm, goal)

    def one(q, _):
        change, size_p, size_r = network.step(jnp, params, arm, q, goal_p, goal_r)
        low, high = arm["lo"] + LIMIT_MARGIN, arm["hi"] - LIMIT_MARGIN
        moved = jnp.clip(q + change, low, high)
        crowd = jnp.exp(-12 * (moved - low)) + jnp.exp(-12 * (high - moved))
        crowd = jnp.sum(crowd * arm["mask"], -1)
        return moved, (size_p + 0.4 * size_r, crowd, jnp.sum(change**2, -1))

    q, (error, crowd, effort) = jax.lax.scan(one, start, None, length=horizon)
    first = error[0] + 1e-4
    # Relative error rewards convergence at every scale; the absolute term rewards transfers.
    relative = jnp.sqrt(error[1:] / first + 1e-4)
    total = jnp.mean(relative) + jnp.mean(error) + 0.01 * jnp.mean(crowd) + 0.1 * jnp.mean(effort)
    # Joint travel per unit of pose change: reach the goal without swinging the elbow about.
    swing = jnp.sqrt(jnp.sum((q - start) ** 2, -1) + 1e-6) / (first + 0.05)
    return total + travel * jnp.mean(swing)


@partial(jax.jit, static_argnames=("horizon", "travel"))
def update(params, m, v, t, lr, data, horizon, travel):
    value, grads = jax.value_and_grad(loss)(params, *data, horizon, travel)
    norm = jnp.sqrt(sum(jnp.sum(g**2) for g in jax.tree.leaves(grads)))
    clip = jnp.where(jnp.isfinite(norm), jnp.minimum(1.0, 1.0 / (norm + 1e-9)), 0.0)
    grads = jax.tree.map(lambda g: jnp.nan_to_num(g) * clip, grads)
    m = jax.tree.map(lambda a, g: 0.9 * a + 0.1 * g, m, grads)
    v = jax.tree.map(lambda a, g: 0.999 * a + 0.001 * g * g, v, grads)
    params = jax.tree.map(
        lambda p, a, b: p - lr * (a / (1 - 0.9**t)) / (jnp.sqrt(b / (1 - 0.999**t)) + 1e-8),
        params,
        m,
        v,
    )
    return params, m, v, value


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kind", choices=tuple(SIZES), default="screw")
    parser.add_argument("--arms", choices=("arm1", "arm2", "both", "fleet", "all"), default="both")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--updates", type=int, default=3000)
    parser.add_argument("--batch", type=int, default=128)
    parser.add_argument("--horizon", type=int, default=12)
    parser.add_argument("--lr", type=float, default=2e-3)
    parser.add_argument(
        "--travel",
        type=float,
        default=0.0,
        help="Cost of joint travel; above 0 adds lifts/descents",
    )
    parser.add_argument("--start", type=Path, help="Continue from this policy's weights")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    began = time.perf_counter()
    batch = make_batches(args.arms, np.random.default_rng(args.seed), args.travel > 0)
    params = network.init(args.kind, args.seed, *SIZES[args.kind])
    if args.start:
        params = network.load(args.start)[0]
    params = {k: jnp.asarray(p, jnp.float32) for k, p in params.items()}
    m = v = jax.tree.map(jnp.zeros_like, params)
    history = []
    for t in range(1, args.updates + 1):
        done = t / args.updates
        lr = args.lr * min(1.0, t / 100) * (0.02 + 0.98 * 0.5 * (1 + np.cos(np.pi * done)))
        params, m, v, value = update(
            params, m, v, t, lr, batch(args.batch), args.horizon, args.travel
        )
        history.append(float(value))
        if t % 250 == 0 or t == args.updates:
            recent = float(np.mean(history[-250:]))
            print(json.dumps({"update": t, "loss": round(recent, 4)}), flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    meta = {
        "kind": args.kind,
        "arms": args.arms,
        "seed": args.seed,
        "updates": args.updates,
        "batch": args.batch,
        "horizon": args.horizon,
        "travel": args.travel,
        "parameters": network.count(params),
        "train_seconds": round(time.perf_counter() - began, 1),
    }
    network.save(args.output, params, **meta)
    print(json.dumps(meta))


if __name__ == "__main__":
    main()
