"""Run a trained arm policy inside the adapter: it proposes joints, the adapter verifies."""

from pathlib import Path

import numpy as np

from . import network
from .goals import mount, tile
from .kinematics import LIMIT_MARGIN, from_mujoco

MAX_DECISIONS = 100  # policy steps before the pose is reported unreachable
REFINED = 2e-5  # m: refine a proposal until its position and rotation error are this small
ENOUGH_DECISIONS = 50  # after this many, stop waiting for the slower starts
_NOISE = np.random.default_rng(0).normal(size=(16, 7))  # fixed, so runs replay exactly
VARIATIONS = np.vstack([0.15 * _NOISE[:7], 0.6 * _NOISE[7:]])  # rad


class ArmPolicy:
    """One network driving any number of arms, each described by its own screw table."""

    def __init__(self, path: Path):
        self.path = Path(path)
        self.params, self.meta = network.load(self.path)
        self.arms: dict[str, dict] = {}
        self.solves = self.failures = self.decisions = 0

    def register(self, arm_id: str, model, joints, site_id: int, base_id: int) -> None:
        self.arms[arm_id] = from_mujoco(model, joints, site_id, base_id)

    def propose(self, arm_id, base_p, base_r, starts, goal_p, goal_r) -> np.ndarray:
        """Joint configurations that reach the goal, smallest move first (empty if none).

        ``starts[0]`` is the arm's current pose. The network also works from fixed variations of
        it: from a single start it occasionally (about 1 % of descents) reached the goal by
        swinging a joint a radian or more, and it knows nothing of the arm's own volume, so the
        caller needs alternatives. The caller re-checks each against MuJoCo before using it.
        """
        arm = mount(self.arms[arm_id], base_p, base_r)
        low, high = arm["lo"] + LIMIT_MARGIN, arm["hi"] - LIMIT_MARGIN
        current = np.asarray(starts[0], dtype=float)
        q = np.clip(np.vstack([current, current + VARIATIONS, *starts[1:]]), low, high)
        table = tile(arm, len(q))
        found = np.full(q.shape, np.nan)
        best = np.full(len(q), np.inf)
        self.solves += 1
        for count in range(MAX_DECISIONS):
            self.decisions += 1
            following, error_p, error_r = network.advance(np, self.params, table, q, goal_p, goal_r)
            error = error_p + 0.2 * error_r
            # Keep refining after a start arrives: the first answer inside the tolerance sits at
            # its edge, and rack slots leave less than a millimetre to spare.
            hit = (error_p < 0.00035) & (error_r < 0.0028) & (error < best)
            found[hit], best[hit] = q[hit], error[hit]
            if (best < REFINED).all() or (count >= ENOUGH_DECISIONS and best.min() < REFINED):
                break
            q = following
        refined = best < REFINED
        found = found[refined if refined.any() else np.isfinite(best)]
        self.failures += not len(found)
        return found[np.argsort(np.abs(found - current).max(axis=1), kind="stable")]

    def report(self) -> dict:
        return {
            "policy": self.path.name,
            "kind": self.meta["kind"],
            "trained_on": self.meta["arms"],
            "parameters": self.meta["parameters"],
            "solves": self.solves,
            "unreachable": self.failures,
            "decisions": self.decisions,
        }


def load_policy(controller: str) -> ArmPolicy | None:
    """The shipped shared policy for ``--controller neural``; None keeps the analytic solver."""
    if controller == "analytic":
        return None
    from workshop.robotics.panda import ROOT

    return ArmPolicy(ROOT / "sim" / "policies" / "arm_policy.npz")
