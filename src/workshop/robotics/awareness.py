"""Scene-002 intent, geometric clearance, and bounded physical recovery.

All forecasts use separate MuJoCo data. Live state is changed only through servos.
The scheduler owns this object; presentation reads snapshots without committing grasps.
"""

import math
from collections import deque
from dataclasses import asdict, dataclass, field

import mujoco
import numpy as np


@dataclass(frozen=True)
class SafetyPolicy:
    caution: float = 0.15
    stop: float = 0.05
    environment_caution: float = 0.012
    environment_stop: float = 0.002
    horizon: float = 0.06
    deadlock_seconds: float = 5.0
    incident_attempts: int = 2
    run_attempts: int = 5
    recovery_depth: float = 0.005

    def __post_init__(self):
        for stop, caution in (
            (self.stop, self.caution),
            (self.environment_stop, self.environment_caution),
        ):
            if not 0 < stop < caution or not math.isfinite(caution):
                raise ValueError("Safety distances require finite 0 < stop < caution")
        if min(self.horizon, self.deadlock_seconds, self.recovery_depth) <= 0:
            raise ValueError("Safety windows and recovery depth must be positive")
        if min(self.incident_attempts, self.run_attempts) < 1:
            raise ValueError("Recovery attempts must be positive")


@dataclass
class Incident:
    id: int
    kind: str
    time: float
    arms: list[str]
    tools: list[str]
    predicted: bool
    cause: str
    depth: float = 0.0
    pairs: list[tuple[str, str]] = field(default_factory=list)
    action: str = "freeze"
    attempts: int = 0
    outcome: str = "pending"
    reason: str = ""
    position: list[float] | None = None


CREEP_SCALE = 0.05  # below this share of planned speed an arm counts as blocked
RIGHT_OF_WAY_SECONDS = 30.0  # longest a withdrawn arm waits for the other arm's job


class ClearanceBlocked(RuntimeError):
    """An arm stayed blocked by the environment (not the other arm) past the deadlock window."""


class SafetyEvent(RuntimeError):
    def __init__(self, incident: Incident):
        self.incident = incident
        super().__init__(f"{incident.kind}: {incident.cause}")


@dataclass(frozen=True)
class Clearance:
    distance: float
    stop: float
    caution: float
    bodies: tuple[str, str]
    other_arm: str | None


CONTACT_PHASES = ("Grasp", "Place", "Hand off", "Park", "Regrasp", "Set aside", "Verify")


def _has_body(model, name):
    try:
        model.body(name)
    except KeyError:
        return False
    return True


class Awareness:
    def __init__(self, adapter, policy: SafetyPolicy | None = None):
        self.adapter = adapter
        self.policy = policy or SafetyPolicy()
        self.forecast = mujoco.MjData(adapter.model)
        self.incidents: list[Incident] = []
        self.episodes: list[dict] = []
        self.states: dict[str, str] = {}
        self.intents: dict[str, object] = {}
        self.history = {arm: deque(maxlen=500) for arm in adapter.arms}
        self.moving = {arm: [] for arm in adapter.arms}
        self._episodes: dict[str, dict] = {}
        self._speeds: dict[str, float] = {}
        self._blocked_since: dict[str, float] = {}
        self.right_of_way: dict[str, str] = {}  # withdrawn arm -> arm whose job goes first
        self._right_of_way_since: dict[str, float] = {}
        self._sample_step = -1
        self._samples: dict[str, Clearance] = {}
        self._pairs_key = None
        self._pairs = {}
        self._verified: set[str] = set()
        self._disturbed: dict[str, float] = {}
        self.recovering: Incident | None = None
        self.attempts = 0
        self.stored_at_last_recovery = -1  # tools stored when the last recovery began
        self.minimum_clearance: dict[str, float] = {}
        model = adapter.model
        self.body_arms = {}
        for arm_id, arm in adapter.arms.items():
            for name in (*[f"link{i}" for i in range(8)], "hand", "left_finger", "right_finger"):
                self.body_arms[model.body(arm.spec.prefix + name).id] = arm_id
        for name in ("arm2_pedestal", "arm2_carriage", "a2_mount"):
            try:
                self.body_arms[model.body(name).id] = "arm2"
            except KeyError:
                pass
        self.excluded = set(int(value) for value in model.exclude_signature)
        supports = {"workbench", *(h.support_body for h in adapter.manifest.holders)}
        if adapter.manifest.pad is not None:
            supports.add(adapter.manifest.pad.body)
        self._support_bodies = {
            model.body(name).id for name in supports if name and _has_body(model, name)
        }
        self._geom_body_names = [
            model.body(int(model.geom_bodyid[g])).name for g in range(model.ngeom)
        ]

    @property
    def time(self):
        return float(self.adapter.data.time)

    def priority(self, arm_id):
        arm = self.adapter.arms[arm_id]
        phase = self.adapter.arm_phases.get(arm_id, "")
        return (
            bool(arm.held_tool),
            phase.startswith(("Place", "Hand off", "Verify")),
            -list(self.adapter.arms).index(arm_id),
        )

    def carrier(self, tool_id):
        if tool_id is None:
            return None
        for arm_id, arm in self.adapter.arms.items():
            if arm.held_tool == tool_id:
                return arm_id
            # Include a newly closed grasp during lift, before its successful receipt.
            if arm.contact_tool == tool_id and self.adapter.data.ctrl[arm.grip_ctrl] < 128:
                return arm_id
        return None

    def intended(self, first, second):
        a = self.adapter
        model = a.model
        for tool_body, other in ((first, second), (second, first)):
            if not a.tool_mask[tool_body]:
                continue
            tool = model.body(tool_body).name
            arm_id = self.body_arms.get(other)
            if arm_id and a.finger_mask[other] and a.arms[arm_id].contact_tool == tool:
                return True
            carrier = self.carrier(tool)
            if carrier is None:
                continue
            phase = a.arm_phases.get(carrier, "")
            support = model.body(other).name
            placing = phase.startswith(("Place", "Hand off", "Regrasp", "Park", "Verify"))
            if placing and support == a.manifest.holder_for(tool).support_body:
                return True
            if placing and a.manifest.pad and support == a.manifest.pad.body:
                return True
            if phase.startswith(("Grasp", "Lift", "Regrasp", "Park")) and support == "workbench":
                return True
            if phase.startswith(("Grasp", "Lift")) and other in self._support_bodies:
                # A tool picked from beside the pad or leaning on a rack touches that support
                # while the fingers close; it was classed as a carried-tool crash and ended
                # seeds 14 (handoff pad) and 15 (SAE rack).
                return True
        return False

    def contacts(self, data):
        a = self.adapter
        model = a.model
        result = []
        if data.ncon == 0:
            return result
        # Filter penetrating contacts in bulk (same tolerance as scene 001): walking every
        # resting contact in Python each physics step was the largest awareness cost.
        for index in np.flatnonzero(data.contact.dist < -0.0005):
            contact = data.contact[int(index)]
            first, second = (int(model.geom_bodyid[g]) for g in (contact.geom1, contact.geom2))
            arm1, arm2 = self.body_arms.get(first), self.body_arms.get(second)
            name1, name2 = model.body(first).name, model.body(second).name
            carried1 = self.carrier(name1) if a.tool_mask[first] else None
            carried2 = self.carrier(name2) if a.tool_mask[second] else None
            if not (arm1 or arm2 or carried1 or carried2) or self.intended(first, second):
                continue
            if arm1 and arm2 and arm1 != arm2:
                kind = "arm_arm"
            elif arm1 or arm2:
                kind = "arm_environment"
            elif a.tool_mask[first] and a.tool_mask[second]:
                kind = "carried_tool_tool"
            else:
                kind = "carried_tool_storage"
            result.append(
                dict(
                    kind=kind,
                    depth=-float(contact.dist),
                    arms=sorted({v for v in (arm1, arm2, carried1, carried2) if v}),
                    tools=[model.body(b).name for b in (first, second) if a.tool_mask[b]],
                    pair=tuple(sorted((name1, name2))),
                    position=contact.pos.tolist(),
                )
            )
        return result

    def incident(self, kind, arms, *, tools=(), predicted=True, cause="", **kwargs):
        item = Incident(
            len(self.incidents) + 1,
            kind,
            self.time,
            sorted(arms),
            sorted(tools),
            predicted,
            cause,
            **kwargs,
        )
        self.incidents.append(item)
        return item

    def check_contacts(self):
        contacts = self.contacts(self.adapter.data)
        if self.recovering:
            contacts = [c for c in contacts if not self.allowed_recovery_contact(c)]
        if not contacts:
            return
        self.adapter.hold_position()
        # Record every body pair, even when several contacts arrive in one physics step.
        grouped = {}
        for contact in contacts:
            key = (contact["kind"], contact["pair"])
            if key not in grouped or contact["depth"] > grouped[key]["depth"]:
                grouped[key] = contact
        events = []
        for contact in grouped.values():
            events.append(
                self.incident(
                    contact["kind"],
                    contact["arms"],
                    tools=contact["tools"],
                    predicted=False,
                    cause=" / ".join(contact["pair"]),
                    depth=contact["depth"],
                    pairs=[contact["pair"]],
                    position=contact["position"],
                )
            )
        # One unrecoverable contact makes the whole emergency non-recoverable.
        fatal = next((event for event in events if not self.recoverable(event)), None)
        if fatal or self.recovering:
            for event in events:
                event.outcome = "failed"
                event.reason = "Non-recoverable contact or new contact during recovery"
        raise SafetyEvent(fatal or events[0])

    def recoverable(self, incident):
        return (
            incident.predicted
            or incident.kind in {"arm_arm", "carried_tool_tool", "tool_disturbed"}
        ) and (incident.depth <= self.policy.recovery_depth)

    def allowed_recovery_contact(self, contact):
        incident = self.recovering
        return (
            incident is not None
            and contact["pair"] in incident.pairs
            and contact["depth"] <= min(self.policy.recovery_depth, incident.depth + 0.0001)
        )

    def _geom_pairs(self, arm_id):
        a, model = self.adapter, self.adapter.model
        key = tuple(
            (
                aid,
                arm.held_tool,
                arm.contact_tool,
                self.carrier(arm.contact_tool),
                a.arm_phases.get(aid, "").split(" ")[0],
            )
            for aid, arm in a.arms.items()
        )
        if key != self._pairs_key:
            self._pairs_key, self._pairs = key, {}
        if arm_id in self._pairs:
            return self._pairs[arm_id]
        owners = dict(self.body_arms)
        for tool in a.manifest.tools:
            owner = self.carrier(tool.id)
            if owner:
                owners[model.body(tool.id).id] = owner
        geoms = np.flatnonzero(model.geom_contype | model.geom_conaffinity)
        own = [g for g in geoms if owners.get(int(model.geom_bodyid[g])) == arm_id]
        foreign = [g for g in geoms if owners.get(int(model.geom_bodyid[g])) != arm_id]
        pairs = []
        for g in own:
            for h in foreign:
                b, c = int(model.geom_bodyid[g]), int(model.geom_bodyid[h])
                if not (
                    (model.geom_contype[g] & model.geom_conaffinity[h])
                    or (model.geom_contype[h] & model.geom_conaffinity[g])
                ):
                    continue
                if (min(b, c) << 16) + max(b, c) in self.excluded or self.intended(b, c):
                    continue
                if (
                    a.finger_mask[b]
                    and c in self._support_bodies
                    and a.arm_phases.get(arm_id, "").startswith(CONTACT_PHASES)
                ):
                    # Setting down or gripping brings fingertips within a few mm of the support by
                    # design; slowing for it stalled legitimate set-downs into blockers (seed 0).
                    # Actual penetrating contact is still an incident, and paths are preflighted.
                    continue
                pairs.append((g, h, owners.get(c)))
        # Index arrays are rebuilt only when grasps or phases change, not on every clearance
        # sample: rebuilding them from the Python list was the largest remaining cost.
        gs = np.array([p[0] for p in pairs], dtype=int)
        hs = np.array([p[1] for p in pairs], dtype=int)
        radii = model.geom_rbound[gs] + model.geom_rbound[hs] if pairs else np.zeros(0)
        self._pairs[arm_id] = (pairs, gs, hs, radii)
        return self._pairs[arm_id]

    def measure(self, data, arm_id):
        model = self.adapter.model
        pairs, gs, hs, radii = self._geom_pairs(arm_id)
        best = Clearance(self.policy.caution, self.policy.stop, self.policy.caution, ("", ""), None)
        if not pairs:
            return best
        lower = np.linalg.norm(data.geom_xpos[gs] - data.geom_xpos[hs], axis=1) - radii
        score = 1.0
        closest = None
        for i in np.flatnonzero(lower < self.policy.caution):
            g, h, other = pairs[i]
            stop = self.policy.stop if other else self.policy.environment_stop
            caution = self.policy.caution if other else self.policy.environment_caution
            if lower[i] > caution:
                continue
            distance = float(mujoco.mj_geomDistance(model, data, int(g), int(h), caution, None))
            value = (distance - stop) / (caution - stop)
            if value < score:
                score = value
                closest = (distance, stop, caution, g, h, other)
        if closest is not None:  # name the bodies once, not for every closer candidate
            distance, stop, caution, g, h, other = closest
            best = Clearance(
                distance,
                stop,
                caution,
                (self._geom_body_names[g], self._geom_body_names[h]),
                other,
            )
        return best

    def pose_forecast(self, segment, progress):
        a, data = self.adapter, self.forecast
        data.qpos[:] = a.data.qpos
        data.qvel[:] = 0
        u = min(1.0, max(0.0, progress))
        blend = u**3 * (10 - 15 * u + 6 * u * u)
        q = segment.q_start + (segment.q_end - segment.q_start) * blend
        arm = a.arms[segment.arm_id]
        if segment.kind == "hinge":
            data.qpos[a._hinge_qpos] = q[0]
        else:
            data.qpos[arm.qpos] = q
        mujoco.mj_kinematics(a.model, data)
        for runtime in a.arms.values():
            tool = runtime.held_tool or runtime.contact_tool
            if not tool or self.carrier(tool) != runtime.spec.id:
                continue
            old_rotation = a.data.site_xmat[runtime.site_id].reshape(3, 3)
            rotation = data.site_xmat[runtime.site_id].reshape(3, 3)
            body = a.data.body(tool)
            qpos = data.joint(f"free_{tool}").qpos
            qpos[:3] = data.site_xpos[runtime.site_id] + rotation @ (
                old_rotation.T @ (body.xpos - a.data.site_xpos[runtime.site_id])
            )
            mujoco.mju_mat2Quat(
                qpos[3:], (rotation @ old_rotation.T @ body.xmat.reshape(3, 3)).ravel()
            )
        # Clearance only reads geometry poses (mj_geomDistance), so kinematics suffices; a full
        # forward pass per forecast cost more than stepping the physics itself.
        mujoco.mj_kinematics(a.model, data)
        return data

    def episode(self, arm_id, state, cause="", outcome="resumed"):
        active = self._episodes.get(arm_id)
        if active and (state == "moving" or active["state"] != state or active["cause"] != cause):
            active.update(end=self.time, duration=self.time - active["start"], outcome=outcome)
            self._episodes.pop(arm_id)
        if state != "moving" and arm_id not in self._episodes:
            active = dict(
                arm=arm_id,
                state=state,
                cause=cause,
                start=self.time,
                end=None,
                duration=0.0,
                outcome="active",
            )
            self.episodes.append(active)
            self._episodes[arm_id] = active
        self.states[arm_id] = state

    def waiting(self, arm_id, cause, environment=False):
        self.episode(arm_id, "yielding", cause)
        active = self._episodes[arm_id]
        if self.time - active["start"] >= self.policy.deadlock_seconds:
            if environment:
                # Seed 14: a wrench against the pad was escalated as a deadlock four times,
                # each withdrawing the other arm, which could not help.
                raise ClearanceBlocked(
                    f"{arm_id} blocked by {cause} for {self.policy.deadlock_seconds:.0f} s"
                )
            raise SafetyEvent(self.incident("deadlock", self.adapter.arms, cause=cause))

    def speed(self, segment, progress, duration):
        if self.recovering:
            self._blocked_since.clear()  # a recovery starts every blocked clock afresh
            return 1.0
        a, arm_id = self.adapter, segment.arm_id
        # A common live snapshot for both workers, refreshed at the 100 Hz guard rate.
        sample_step = a._step_count // 5
        if sample_step != self._sample_step:
            self._sample_step = sample_step
            self._samples = {aid: self.measure(a.data, aid) for aid in a.arms}
            self._speeds.clear()
        if arm_id in self._speeds:
            return self._speeds[arm_id]
        current = self._samples[arm_id]
        predicted = self.measure(
            self.pose_forecast(segment, progress + self.policy.horizon / duration), arm_id
        )
        sample = min(
            (current, predicted), key=lambda c: (c.distance - c.stop) / (c.caution - c.stop)
        )
        cause = " / ".join(sample.bodies)
        key = "arms" if sample.other_arm else "environment"
        self.minimum_clearance[key] = min(
            self.minimum_clearance.get(key, math.inf), current.distance
        )
        closing = predicted.distance < current.distance - 0.00001
        # A path that increases an already small clearance may withdraw from it.
        scale = (
            1.0
            if not closing
            else float(
                np.clip((sample.distance - sample.stop) / (sample.caution - sample.stop), 0.0, 1.0)
            )
        )
        if (
            closing
            and sample.other_arm
            and sample.distance < sample.caution
            and sample.other_arm in self.intents
            and self.priority(arm_id) < self.priority(sample.other_arm)
        ):
            scale = 0.0
        if scale == 0:
            self.waiting(arm_id, cause, environment=sample.other_arm is None)
        else:
            self.episode(arm_id, "slowing" if scale < 1 else "moving", cause)
        self._check_stall(arm_id, scale, sample, cause)
        self._speeds[arm_id] = scale
        return scale

    def _check_stall(self, arm_id, scale, sample, cause):
        """Escalate an arm that has barely moved for the deadlock window, whatever the cause.

        Slowing scales with clearance, so an arm creeping at a few percent of its speed, or
        whose closest body pair kept changing (restarting the yield episode), never reached
        the deadlock check: both arms stood frozen by each other in the viewer (seed 7).
        Blocked by the other arm, this is a recoverable deadlock; blocked by the environment,
        the job becomes a blocker that the planner withdraws and retries.
        """
        if scale >= CREEP_SCALE:
            self._blocked_since.pop(arm_id, None)
            return
        since = self._blocked_since.setdefault(arm_id, self.time)
        if self.time - since < self.policy.deadlock_seconds:
            return
        self._blocked_since.pop(arm_id, None)
        if sample.other_arm:
            raise SafetyEvent(
                self.incident(
                    "deadlock", [arm_id, sample.other_arm], cause=f"{arm_id} blocked by {cause}"
                )
            )
        raise ClearanceBlocked(
            f"{arm_id} blocked by {cause} for {self.policy.deadlock_seconds:.0f} s"
        )

    def note_motion(self, arm_id, moving):
        if not moving:
            return
        spans = self.moving[arm_id]
        end = self.time + self.adapter.model.opt.timestep
        if spans and abs(spans[-1][1] - self.time) < 1e-8:
            spans[-1][1] = end
        else:
            spans.append([self.time, end])
        if not self.recovering and self.adapter._step_count % 5 == 0:
            arm = self.adapter.arms[arm_id]
            self.history[arm_id].append(
                (
                    self.time,
                    self.adapter.data.qpos[arm.qpos].copy(),
                    arm.held_tool,
                    arm.contact_tool,
                )
            )

    def watch_storage(self):
        if self.recovering or self.adapter._step_count % 50:
            return
        for tool in sorted(self._verified):
            if self.adapter.verify_tool_location(tool):
                self._disturbed.pop(tool, None)
            else:
                since = self._disturbed.setdefault(tool, self.time)
                if self.time - since >= 0.25:
                    self._verified.remove(tool)
                    self._disturbed.pop(tool, None)
                    raise SafetyEvent(
                        self.incident(
                            "tool_disturbed",
                            self.adapter.arms,
                            tools=[tool],
                            predicted=False,
                            cause=tool,
                            position=self.adapter.tool_pose(tool)[0].tolist(),
                        )
                    )

    def grant_right_of_way(self, winner, loser):
        """After a deadlock, the withdrawn arm takes no new job until the other arm's job ends.

        Withdrawing alone changed nothing: both arms were handed the same jobs again and met
        in the same place every 6.8 s until the recovery bound ended the run (seed 0: six
        deadlocks between link6 and a2_link5).
        """
        self.right_of_way[loser] = winner
        self._right_of_way_since[loser] = self.time
        self.episode(loser, "yielding", f"right of way to {winner}")

    def right_of_way_expired(self, loser):
        since = self._right_of_way_since.get(loser, self.time)
        return self.time - since >= RIGHT_OF_WAY_SECONDS

    def release_right_of_way(self, *, winner=None, loser=None, outcome="resumed"):
        for waiting, holder in list(self.right_of_way.items()):
            if waiting == loser or holder == winner:
                self.right_of_way.pop(waiting)
                self._right_of_way_since.pop(waiting, None)
                self.episode(waiting, "moving", outcome=outcome)

    def finish(self, outcome):
        for arm_id in list(self._episodes):
            self.episode(arm_id, "moving", outcome=outcome)
        for event in self.incidents:
            if event.outcome == "pending":
                event.outcome, event.reason = "failed", "Run ended before recovery completed"

    def report(self):
        episodes = [dict(item) for item in self.episodes]
        for item in episodes:
            if item["end"] is None:
                item["duration"] = self.time - item["start"]
        return dict(
            incidents=[asdict(item) for item in self.incidents],
            yield_episodes=episodes,
            incident_free=not self.incidents,
            safety_policy=asdict(self.policy),
            minimum_clearance=self.minimum_clearance,
        )
