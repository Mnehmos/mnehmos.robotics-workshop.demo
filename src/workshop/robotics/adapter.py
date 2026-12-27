"""MuJoCo adapter: the only owner of physical state and actuator commands.

Manifest-driven: one arm runtime per declared arm (fixed or hinge-deployed), holder-kind
placement verification, deterministic tool-to-arm allocation. Scene 001 keeps the v0.1
behavior: same HOME, same guards, same tolerances.

Motion is step-synchronized. Every motion and action exists as a task that sets only its
own arm's actuators and yields once per physics step (the yielded value says whether the
display may be notified on that step). ``run_task`` drives one task through ``_step``; the
blocking methods (``move``, ``pick``, ...) are exactly that, so single-arm execution keeps
its original step order and seeded results.
"""

import math
from collections.abc import Callable, Iterator
from dataclasses import dataclass

import mujoco
import numpy as np

from workshop.scenes import SceneManifest, get_scene
from workshop.world.catalog import PEG_GRASP_SHIFT, grip_shift, rest_half_height
from workshop.world.layout import footprint, overlaps, random_layout, sample_scatter
from workshop.world.models import (
    ARM_DEPLOYING,
    ARM_STOWED,
    ARM_STOWING,
    ARM_WORKING,
    ArmSpec,
    HolderSpec,
    StagingSpot,
    StorageKind,
    ToolSpec,
    ToolState,
    WorkspaceState,
)

from .attention import CONTROLLERS, attention_step
from .awareness import Awareness, ClearanceBlocked, SafetyEvent
from .scene import STOWED_ANGLE, build_scene

HOME = np.array([0.0, -0.45, 0.0, -2.25, 0.0, 1.8, 0.785398])

Task = Iterator[bool]
TUCK = np.array([0.0, -0.9, 0.0, -2.7, 0.0, 2.3, 0.785398])  # hand held close over the base
MAX_CONFLICT_WAIT = 10.0  # s an arm waits for the other arm's motion to clear its path
MAX_ZONE_WAIT = 30.0  # s an arm waits for the shared zone held by the other arm
LEASE_MARGIN = 0.10  # m beyond the shared band on each side: a gripper hand's half-length
LEASE_HALF_Y = 0.40  # m: the lease is about the pad, not the whole band's length in y
# Wall-peg tools are gripped this far from their centre, away from the hang point, so the
# hand hangs between peg rows instead of among neighbouring pegs (wrench_m8, pry bars).


class MotionError(RuntimeError):
    """An action failed a deterministic physical guard."""


class Cancelled(MotionError):
    """Execution was cancelled by the operator."""


def down_rotation(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.0]])


def approach_rotation(yaw: float) -> np.ndarray:
    """Gripper approach along -y (into the back wall), for hanging a wrench on a peg."""
    return np.array([[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]]) @ down_rotation(yaw)


def _min_jerk(u: float) -> float:
    return u**3 * (10 - 15 * u + 6 * u * u)


def rotation_error(target: np.ndarray, actual: np.ndarray) -> np.ndarray:
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, (target @ actual.T).ravel())
    velocity = np.empty(3)
    mujoco.mju_quat2Vel(velocity, quat, 1.0)
    return velocity


@dataclass
class ArmRuntime:
    spec: ArmSpec
    qpos: np.ndarray
    dofs: np.ndarray
    limits: np.ndarray
    site_id: int
    ctrl: np.ndarray
    grip_ctrl: int
    finger_joints: tuple[str, str]
    held_tool: str | None = None
    contact_tool: str | None = None
    state: str = ARM_WORKING
    grip_distance: float = 0.0  # tool centre to grasp site, measured when lifted


@dataclass
class MotionSegment:
    """One servoed motion: simulated start/end and joint (or hinge-angle) endpoints."""

    arm_id: str
    t_start: float
    t_end: float
    q_start: np.ndarray
    q_end: np.ndarray
    kind: str = "arm"  # "arm" joint servo or "hinge" deploy swing


class MujocoAdapter:
    def __init__(
        self,
        seed: int = 7,
        scene: str = "001",
        scatter: str = "clear",
        *,
        controller: str = "baseline",
    ):
        if controller not in CONTROLLERS:
            raise ValueError(f"Unknown IK controller: {controller}")
        self.controller = controller
        self.manifest: SceneManifest = get_scene(scene)
        self.profile_name = scatter
        self.model = mujoco.MjModel.from_xml_string(build_scene(manifest=self.manifest))
        self.data = mujoco.MjData(self.model)
        self.scratch = mujoco.MjData(self.model)
        self.arms: dict[str, ArmRuntime] = {}
        for spec in self.manifest.arms:
            prefix = spec.prefix
            joints = np.array([self.model.joint(f"{prefix}joint{i}").id for i in range(1, 8)])
            self.arms[spec.id] = ArmRuntime(
                spec=spec,
                qpos=self.model.jnt_qposadr[joints],
                dofs=self.model.jnt_dofadr[joints],
                limits=self.model.jnt_range[joints].copy(),
                site_id=self.model.site(f"{prefix}grasp").id,
                ctrl=np.array(
                    [self.model.actuator(f"{prefix}actuator{i}").id for i in range(1, 8)]
                ),
                grip_ctrl=self.model.actuator(f"{prefix}actuator8").id,
                finger_joints=(f"{prefix}finger_joint1", f"{prefix}finger_joint2"),
            )
        self._hinge_qpos = None
        self._hinge_ctrl = None
        if any(arm.spec.mount == "pedestal_hinge" for arm in self.arms.values()):
            self._hinge_qpos = self.model.jnt_qposadr[self.model.joint("deploy_hinge").id]
            self._hinge_ctrl = self.model.actuator("deploy_servo").id

        robot_bodies = set()
        for spec in self.manifest.arms:
            prefix = spec.prefix
            for name in (*[f"link{i}" for i in range(8)], "hand", "left_finger", "right_finger"):
                robot_bodies.add(self.model.body(f"{prefix}{name}").id)
        for name in ("arm2_pedestal", "arm2_carriage", "a2_mount"):
            try:
                robot_bodies.add(self.model.body(name).id)
            except KeyError:
                pass
        self.robot_mask = np.zeros(self.model.nbody, dtype=bool)
        self.robot_mask[list(robot_bodies)] = True
        finger_ids = set()
        for spec in self.manifest.arms:
            for name in ("left_finger", "right_finger"):
                finger_ids.add(self.model.body(f"{spec.prefix}{name}").id)
        self.finger_mask = np.zeros(self.model.nbody, dtype=bool)
        self.finger_mask[list(finger_ids)] = True
        self._handoff_wall = None
        self._finger_geoms = {}
        if controller == "attention" and self.manifest.pad is not None:
            self._handoff_wall = self.model.geom("wall_panel").id
            for spec in self.manifest.arms:
                bodies = [
                    self.model.body(spec.prefix + side + "_finger").id for side in ("left", "right")
                ]
                collision = (self.model.geom_contype | self.model.geom_conaffinity) != 0
                self._finger_geoms[spec.id] = np.flatnonzero(
                    np.isin(self.model.geom_bodyid, bodies) & collision
                )
        self.tool_mask = np.zeros(self.model.nbody, dtype=bool)
        self.tool_mask[[self.model.body(tool.id).id for tool in self.manifest.tools]] = True
        self.held_tool = None  # back-compat view of arm1's gripper
        self.phase = "Ready"
        self.arm_phases: dict[str, str] = {}
        self.segments: list[MotionSegment] = []
        self.active_segments: dict[str, MotionSegment] = {}
        self.zone_holder: str | None = None
        self._reach_cache: dict[tuple, bool] = {}
        self.on_step: Callable[[], None] | None = None
        self.cancel_requested = False
        self.grasp_evidence: list[dict] = []
        self.checked_segments = 0
        self.ik_fallbacks = 0
        self._step_count = 0
        self.awareness: Awareness | None = None
        self.reset(seed)

    # ------------------------------------------------------------------ reset

    def reset(self, seed: int, scatter: str | None = None) -> None:
        self.awareness = None
        if scatter is not None:
            self.profile_name = scatter
        profile = self.manifest.profile(self.profile_name)
        self.seed = seed
        mujoco.mj_resetData(self.model, self.data)
        for arm in self.arms.values():
            self.data.qpos[arm.qpos] = HOME
            self.data.ctrl[arm.ctrl] = HOME
            self.data.ctrl[arm.grip_ctrl] = 255
            for joint in arm.finger_joints:
                self.data.joint(joint).qpos[0] = 0.04
            arm.held_tool = None
            arm.contact_tool = None
            arm.state = (
                ARM_STOWED if (arm.spec.stowed_start and arm.spec.deployable) else ARM_WORKING
            )
        if self._hinge_qpos is not None:
            angle = STOWED_ANGLE if any(a.state == ARM_STOWED for a in self.arms.values()) else 0.0
            self.data.qpos[self._hinge_qpos] = angle
            self.data.ctrl[self._hinge_ctrl] = angle
        if self.manifest.id == "001":
            layout = random_layout(seed)
            for pose in layout:
                qpos = self.data.joint(f"free_wrench_{pose.size}").qpos
                qpos[:3] = pose.position
                qpos[3:] = [math.cos(pose.yaw / 2), 0, 0, math.sin(pose.yaw / 2)]
        else:
            for pose in sample_scatter(self.manifest, profile, seed):
                qpos = self.data.joint(f"free_{pose.tool_id}").qpos
                qpos[:3] = (pose.x, pose.y, pose.z)
                if self.manifest.tool(pose.tool_id).kind.value.startswith("socket"):
                    qpos[3:] = [1, 0, 0, 0]
                else:
                    qpos[3:] = [math.cos(pose.yaw / 2), 0, 0, math.sin(pose.yaw / 2)]
        self.held_tool = None
        self.cancel_requested = False
        self.grasp_evidence = []
        self.checked_segments = 0
        self.ik_fallbacks = 0
        self._step_count = 0
        self.phase = "Ready"
        self.arm_phases = {}
        self.segments = []
        self.active_segments = {}
        self.zone_holder = None
        self._blocked_grasps: dict[str, dict] = {}
        self._idle_clear_tried: dict[str, tuple] = {}
        mujoco.mj_forward(self.model, self.data)
        self.settle(0.35, notify=False)
        if self.manifest.id == "002":
            self.awareness = Awareness(self)

    # ------------------------------------------------------------ properties

    @property
    def arm1(self) -> ArmRuntime:
        return next(iter(self.arms.values()))

    @property
    def arm_qpos(self) -> np.ndarray:
        return self.arm1.qpos

    @property
    def site_id(self) -> int:
        return self.arm1.site_id

    def arm_states(self) -> dict[str, str]:
        return {arm_id: arm.state for arm_id, arm in self.arms.items()}

    def owning_arm_id(self, tool_id: str) -> str:
        return self.manifest.holder_for(tool_id).arm_id

    def workspace_box(self, arm_id: str) -> tuple[tuple[float, float], ...]:
        box = self.arms[arm_id].spec.workspace
        return box[0], box[1], box[2]

    def tcp(self, arm_id: str | None = None) -> np.ndarray:
        arm = self.arms[arm_id] if arm_id else self.arm1
        return self.data.site_xpos[arm.site_id].copy()

    def _set_phase(self, arm_id: str, text: str) -> None:
        """Record an arm's current action; with one arm the combined phase is that text."""
        self.arm_phases[arm_id] = text
        self._compose_phase()

    def _clear_phase(self, arm_id: str) -> None:
        """Forget a finished arm's action so the combined phase names arms still working."""
        self.arm_phases.pop(arm_id, None)
        if self.arm_phases:
            self._compose_phase()

    def _compose_phase(self) -> None:
        if len(self.arm_phases) == 1:
            self.phase = next(iter(self.arm_phases.values()))
        else:
            self.phase = " | ".join(
                f"{arm.upper()} {value}" for arm, value in self.arm_phases.items()
            )

    # ------------------------------------------------------------- simulation

    def _step(self, notify: bool = True) -> None:
        """Advance physics one step with the per-step guards every task relies on."""
        if self.cancel_requested:
            self.hold_position()
            raise Cancelled("Run cancelled. Reset to start a new scenario.")
        mujoco.mj_step(self.model, self.data)
        self._step_count += 1
        if not np.isfinite(self.data.qpos).all():
            raise MotionError("Simulation became non-finite.")
        if self.awareness:
            self.awareness.check_contacts()
            self.awareness.watch_storage()
        if self._step_count % 5 == 0:
            if not self.awareness:
                self.assert_safe_contacts(self.data)
            if notify and self.on_step:
                self.on_step()

    def run_task(self, task: Task) -> None:
        """Drive one task to completion: it sets actuators, then physics steps once."""
        for notify in task:
            self._step(notify)

    def run_concurrent(self, arm_ids, next_task, *, serial=False, recheck_seconds=0.1) -> None:
        while True:
            try:
                self._run_concurrent_once(
                    arm_ids, next_task, serial=serial, recheck_seconds=recheck_seconds
                )
                return
            except SafetyEvent as exc:
                self.recover(exc.incident)

    def _run_concurrent_once(
        self,
        arm_ids: list[str],
        next_task: Callable[[str], Task | None],
        *,
        serial: bool = False,
        recheck_seconds: float = 0.1,
    ) -> None:
        """Advance every arm's current task in the same physics steps until all arms idle.

        ``next_task(arm_id)`` is asked for work whenever that arm is free; ``None`` means
        nothing to do yet (the arm holds position and is asked again after
        ``recheck_seconds``). The loop ends when no task is active and every arm has just
        answered ``None``. Any exception stops every arm where it is. With ``serial=True``
        a task only starts while no other task is active (the one-at-a-time baseline).
        """
        active: dict[str, Task] = {}
        next_ask = dict.fromkeys(arm_ids, 0)
        recheck_steps = max(1, round(recheck_seconds / self.model.opt.timestep))
        step = 0
        try:
            while True:
                everyone = not active
                answers = 0
                for arm_id in arm_ids:
                    if arm_id in active or (serial and active):
                        continue
                    if not everyone and step < next_ask[arm_id]:
                        continue
                    safety = self.awareness
                    if safety is not None and arm_id in safety.right_of_way:
                        if safety.right_of_way_expired(arm_id):
                            safety.release_right_of_way(loser=arm_id, outcome="timed out")
                        else:
                            # Waiting for the other arm's job: neither idle nor working.
                            next_ask[arm_id] = step + recheck_steps
                            continue
                    task = next_task(arm_id)
                    if task is None and safety is not None:
                        task = self._clear_idle_task(arm_id)
                    if task is None:
                        next_ask[arm_id] = step + recheck_steps
                        answers += 1
                        if safety is not None:  # an idle winner releases the arm waiting on it
                            safety.release_right_of_way(winner=arm_id, outcome="winner idle")
                    else:
                        active[arm_id] = task
                if not active and everyone and answers == len(arm_ids):
                    return
                for arm_id in list(active):
                    try:
                        next(active[arm_id])
                    except StopIteration:
                        del active[arm_id]
                        next_ask[arm_id] = step
                        if self.awareness is not None:
                            self.awareness.release_right_of_way(
                                winner=arm_id, outcome="winner finished"
                            )
                self._step(True)
                step += 1
        except BaseException:
            self.hold_position()
            for task in active.values():
                task.close()
            self.active_segments.clear()
            if self.awareness:
                self.awareness.intents.clear()
            raise

    def recover(self, incident) -> None:
        """Freeze, reverse a bounded observed path, re-observe, then let workers replan."""
        safety = self.awareness
        self.hold_position()
        if not safety or not safety.recoverable(incident) or incident.outcome == "failed":
            incident.outcome, incident.reason = (
                "failed",
                "Contact class or depth is not recoverable",
            )
            raise MotionError(f"{incident.kind}: {incident.cause}; {incident.reason}")
        safety.recovering = incident
        try:
            last_error = "No recent verified withdrawal path"
            stored = sum(self.verify_tool_location(tool.id) for tool in self.manifest.tools)
            if stored > safety.stored_at_last_recovery:
                # Six recoveries that each let the cleanup advance ended seed 7 at 30/37; the
                # bound is meant to stop loops, so it counts recoveries without progress.
                safety.attempts = 0
            safety.stored_at_last_recovery = stored
            while incident.attempts < safety.policy.incident_attempts:
                if safety.attempts >= safety.policy.run_attempts:
                    last_error = "Per-run recovery attempt bound exceeded"
                    break
                incident.attempts += 1
                safety.attempts += 1
                candidates = [aid for aid in incident.arms if aid in self.arms]
                # Withdraw an idle arm before a working one: an arm left parked on the pad with no
                # job never moved while the working arm was withdrawn five times (seed 7).
                ranked = sorted(
                    candidates or list(self.arms),
                    key=lambda aid: (aid in safety.intents, safety.priority(aid)),
                )
                # Withdraw the idle or lower-priority arm first; if that withdrawal is itself
                # blocked, the next attempt withdraws the other arm (seed 0: arm 2's reverse path
                # collided with arm 1's hand on both attempts and the run ended at 32/37).
                arm_id = ranked[(incident.attempts - 1) % len(ranked)]
                for aid in self.arms:
                    safety.episode(
                        aid,
                        "recovering" if aid == arm_id else "halted",
                        f"{incident.kind}: {incident.cause}",
                        outcome="escalated",
                    )
                arm = self.arms[arm_id]
                incident.action = f"withdraw {arm_id}, re-observe, replan"
                try:
                    if incident.kind != "tool_disturbed":
                        history = []
                        for stamp, pose, held, contact in reversed(safety.history[arm_id]):
                            if held != arm.held_tool or contact != arm.contact_tool:
                                break  # never reverse across a grasp or release
                            history.append(pose)
                            if self.data.time - stamp >= 2.0:
                                break
                        if not history:
                            if not incident.predicted:
                                raise MotionError(last_error)
                            # An idle blocker may have no motion history. Deadlock withdrawal
                            # still requires a fresh swept path; this is not contact recovery.
                            history = [HOME.copy()]
                        for pose in history[::10] + history[-1:]:
                            delta = float(np.max(np.abs(pose - self.data.qpos[arm.qpos])))
                            yield_seconds = max(
                                0.08, delta * 1.875 / 0.6, math.sqrt(delta * 5.78 / 3.0)
                            )
                            self.run_task(self._servo_task(arm, pose, yield_seconds))
                        self.settle(0.15)
                        if safety.contacts(self.data):
                            raise MotionError("Withdrawal did not clear the contact")
                        if incident.kind == "deadlock" and not self._arm_clear(arm_id):
                            # A yielding arm records no motion, so its reversed path was its
                            # own pose: it stayed parked 52 mm from the other arm, which crept
                            # at 1-2 % speed into the next deadlock (seed 7, six in a row).
                            # Pull it clear along a checked transit instead.
                            self.run_task(self._transit_task(arm, self.tcp(arm_id)))
                            self.settle(0.15)
                            if not self._arm_clear(arm_id):
                                raise MotionError(
                                    "Withdrawal did not open clearance from the other arm"
                                )
                    else:
                        self.settle(0.5)
                    for aid, runtime in self.arms.items():
                        expected = runtime.held_tool
                        state = self.observe(commit=aid)
                        if expected and state.held.get(aid) != expected:
                            if not any(
                                self.can_pick(expected, candidate) for candidate in self.arms
                            ):
                                raise MotionError(f"Grasp lost; no arm can recover {expected}")
                        runtime.contact_tool = runtime.held_tool
                    for tool in incident.tools:
                        if (
                            not self.verify_tool_location(tool)
                            and not any(a.held_tool == tool for a in self.arms.values())
                            and not any(self.can_pick(tool, aid) for aid in self.arms)
                        ):
                            raise MotionError(f"Disturbed tool is unreachable: {tool}")
                    incident.outcome = "recovered"
                    incident.reason = "World re-observed; remaining work must still verify"
                    self.zone_holder = None
                    self._reach_cache.clear()
                    safety.intents.clear()
                    for aid in self.arms:
                        safety.episode(aid, "moving", outcome="replanned")
                    others = [aid for aid in incident.arms if aid in self.arms and aid != arm_id]
                    if incident.kind in {"deadlock", "arm_arm"} and others:
                        safety.grant_right_of_way(winner=others[0], loser=arm_id)
                        incident.action = (
                            f"withdraw {arm_id}, give {others[0]} right of way, replan"
                        )
                    return
                except MotionError as exc:
                    last_error = str(exc)
                    self.hold_position()
            incident.outcome, incident.reason = "failed", last_error
            raise MotionError(
                f"{incident.kind}: recovery abandoned after {incident.attempts} "
                f"attempts: {last_error}"
            )
        finally:
            safety.recovering = None

    def is_blocker(self, error: BaseException) -> bool:
        """Whether a failed job may be retried instead of ending the run (scene 002 only).

        A blocker is an ordinary motion or verification failure inside one arm's job: no IK
        solution, a path that stays blocked, a grasp or placement that does not verify, a tool
        that lands off its pad spot. Cancellation and safety events are never blockers; safety
        events have their own bounded recovery.
        """
        return (
            self.awareness is not None
            and isinstance(error, (MotionError, ValueError, ClearanceBlocked))
            and not isinstance(error, Cancelled)
        )

    def blocked_task(self, arm_id: str, cause: str, tools=()) -> Task:
        """Recover one arm from a blocker while the other arm keeps working.

        A socket released 26 mm off its pad spot (2 mm past tolerance) ended a whole seed-0 run
        at 17/37 although the tool could simply be picked up again. The arm stops its own
        motion, withdraws 8 cm and returns home along collision-checked paths (holding still
        if either is blocked), and the planner re-observes and retries. Returns the incident.
        """
        arm = self.arms[arm_id]
        self.active_segments.pop(arm_id, None)
        self.data.ctrl[arm.ctrl] = self.data.qpos[arm.qpos]
        incident = None
        if self.awareness is not None:
            self.awareness.intents.pop(arm_id, None)
            incident = self.awareness.incident(
                "task_failure",
                [arm_id],
                tools=list(tools),
                predicted=False,
                cause=cause,
                action=f"withdraw {arm_id}, re-observe, retry",
                position=self.tcp(arm_id).tolist(),
            )
            incident.attempts = 1
        self._set_phase(arm_id, "Recovering from blocker")
        try:
            rotation = self.data.site_xmat[arm.site_id].reshape(3, 3).copy()
            lift = self.tcp(arm_id) + np.array([0.0, 0.0, 0.08])
            try:
                yield from self.move_task(
                    lift, rotation=rotation, arm_id=arm_id, duration=0.8, transit=False
                )
            except (MotionError, ClearanceBlocked):
                pass  # no clear lift here; still try the way home
            if arm.state == ARM_WORKING:
                home = HOME.copy()
                delta = float(np.max(np.abs(home - self.data.qpos[arm.qpos])))
                try:
                    yield from self._servo_task(arm, home, max(1.0, delta * 1.875 / 1.2))
                except (MotionError, ClearanceBlocked):
                    self.data.ctrl[arm.ctrl] = self.data.qpos[arm.qpos]  # hold where it is
            yield from self._settle_task(0.2)
            if incident is not None:
                incident.outcome = "recovered"
                incident.reason = "Arm withdrawn; world re-observed; work re-queued"
        finally:
            self.active_segments.pop(arm_id, None)
            self._release_zone(arm)
            self._clear_phase(arm_id)
        return incident

    def _clear_idle_task(self, arm_id: str) -> Task | None:
        """A move home for an idle arm that is parked where it can block the other arm.

        After a recovery cut its job short, arm 2 stayed with its gripper on the handoff pad and
        no work to do; arm 1 met it there and deadlocked six times until the run ended (seed 7).
        An idle arm low over the bench or inside the shared pad area goes home, once per pose.
        """
        arm = self.arms[arm_id]
        if arm.state != ARM_WORKING or arm.held_tool:
            return None
        pose = self.data.qpos[arm.qpos]
        if float(np.max(np.abs(pose - HOME))) < 0.05:
            return None
        tcp = self.tcp(arm_id)
        if not (self._in_shared_zone(tcp) or tcp[2] < 0.15):
            return None
        key = tuple(np.round(pose, 2))
        if self._idle_clear_tried.get(arm_id) == key:
            return None  # already tried from this pose; do not loop
        self._idle_clear_tried[arm_id] = key
        return self._idle_home_task(arm)

    def _idle_home_task(self, arm: ArmRuntime) -> Task:
        arm_id = arm.spec.id
        self._set_phase(arm_id, "Clearing the way")
        try:
            rotation = self.data.site_xmat[arm.site_id].reshape(3, 3).copy()
            lift = self.tcp(arm_id) + np.array([0.0, 0.0, 0.08])
            try:
                yield from self.move_task(
                    lift, rotation=rotation, arm_id=arm_id, duration=0.8, transit=False
                )
            except (MotionError, ClearanceBlocked):
                pass
            home = HOME.copy()
            delta = float(np.max(np.abs(home - self.data.qpos[arm.qpos])))
            try:
                yield from self._servo_task(arm, home, max(1.0, delta * 1.875 / 1.2))
            except (MotionError, ClearanceBlocked):
                self.data.ctrl[arm.ctrl] = self.data.qpos[arm.qpos]  # hold where it is
            yield from self._settle_task(0.15)
        finally:
            self.active_segments.pop(arm_id, None)
            self._release_zone(arm)
            self._clear_phase(arm_id)

    def _arm_clear(self, arm_id: str) -> bool:
        """Whether an arm's closest approach to the other arm leaves half its caution band."""
        safety = self.awareness
        clearance = safety.measure(self.data, arm_id)
        margin = safety.policy.stop + 0.5 * (safety.policy.caution - safety.policy.stop)
        return clearance.other_arm is None or clearance.distance >= margin

    def _other_arm_moving(self, arm_id: str) -> bool:
        return any(other != arm_id for other in self.active_segments)

    def _in_shared_zone(self, point) -> bool:
        """Whether a gripper point lies in the leased area around the handoff pad.

        The lease covers the band both arms reach plus a hand's half-length on each side,
        and only near the pad in y: an arm waiting for the lease at x 0.547, just outside
        the band, stood in the path of the other arm's pad approach (seed 1). Wall pegs,
        socket rails, and the SAE rack stay outside it, so their work stays simultaneous.
        """
        zone = self.manifest.shared_zone
        if zone is None:
            return False
        x, y = float(point[0]), float(point[1])
        return zone[0] - LEASE_MARGIN <= x <= zone[1] + LEASE_MARGIN and abs(y) <= LEASE_HALF_Y

    def _acquire_zone_task(self, arm: ArmRuntime, destination: np.ndarray) -> Task:
        """Wait (holding position) until this arm may enter the band both arms can reach."""
        if self.manifest.shared_zone is None:
            return
        if self.awareness and self.zone_holder is None:
            return  # intent and measured clearance are primary; explicit leases are fallback
        if not (self._in_shared_zone(destination) or self._in_shared_zone(self.tcp(arm.spec.id))):
            return
        waited = 0.0
        while self.zone_holder not in (None, arm.spec.id):
            if waited >= MAX_ZONE_WAIT:
                raise MotionError(
                    f"{arm.spec.id} waited {MAX_ZONE_WAIT:.0f} s for the shared zone held by "
                    f"{self.zone_holder}."
                )
            yield True
            waited += self.model.opt.timestep
        self.zone_holder = arm.spec.id

    def _release_zone(self, arm: ArmRuntime) -> None:
        if self.zone_holder == arm.spec.id and not self._in_shared_zone(self.tcp(arm.spec.id)):
            self.zone_holder = None

    def _transit_task(self, arm: ArmRuntime, destination: np.ndarray) -> Task:
        """Pull the arm in (HOME, else a tighter tuck), then turn to face the destination.

        Each servo is preflighted; a pull-in whose swept path collides is skipped before any
        motion. The tight tuck alone swept link5 into link2 from a hanging-approach pose.
        """
        base = self.data.body(f"{arm.spec.prefix}link0")
        local = base.xmat.reshape(3, 3).T @ (destination - base.xpos)
        heading = float(
            np.clip(
                math.atan2(local[1], local[0]), arm.limits[0, 0] + 0.015, arm.limits[0, 1] - 0.015
            )
        )
        last_error: MotionError | None = None
        for pose in (HOME, TUCK):
            pulled = pose.copy()
            pulled[0] = self.data.qpos[arm.qpos][0]
            try:
                for target in (pulled, np.r_[heading, pulled[1:]]):
                    delta = float(np.max(np.abs(target - self.data.qpos[arm.qpos])))
                    yield from self._servo_task(arm, target, max(1.0, delta * 1.875 / 1.2))
            except MotionError as exc:
                if self.active_segments.get(arm.spec.id) is not None:
                    raise  # failed mid-motion: nothing safe to retry
                last_error = exc
                continue
            yield from self._settle_task(0.15)
            return
        raise last_error

    def _check_handoff_wall(self, arm: ArmRuntime) -> None:
        """Reserve tracking clearance on loaded transfers to the other arm."""
        if self._handoff_wall is None or not arm.held_tool:
            return
        if self.manifest.holder_for(arm.held_tool).arm_id == arm.spec.id:
            return
        # A nominally clear sweep grazed the top corner under servo lag (002, seed 0).
        # Reject it before dispatch so move_task can preflight the tucked route.
        margin = 0.020
        for geom in self._finger_geoms[arm.spec.id]:
            gap = mujoco.mj_geomDistance(
                self.model, self.scratch, geom, self._handoff_wall, margin, None
            )
            if gap < margin:
                raise MotionError("Insufficient finger clearance at the handoff wall.")

    def _synchronized_preflight(
        self,
        arm: ArmRuntime,
        q0: np.ndarray,
        target: np.ndarray,
        steps: int,
        others: list[MotionSegment],
    ) -> None:
        """Sweep this path against the other arm's in-flight segment on a shared timeline."""
        self.scratch.qpos[:] = self.data.qpos
        self.scratch.qvel[:] = 0
        self.scratch.ctrl[:] = self.data.ctrl
        grips = {}
        for runtime in self.arms.values():
            if runtime.held_tool:
                rotation = self.data.site_xmat[runtime.site_id].reshape(3, 3)
                body = self.data.body(runtime.held_tool)
                grips[runtime.spec.id] = (
                    rotation.T @ (body.xpos - self.data.site_xpos[runtime.site_id]),
                    rotation.T @ body.xmat.reshape(3, 3),
                )
        now = float(self.data.time)
        duration = steps * self.model.opt.timestep
        count = max(
            12,
            math.ceil(float(np.max(np.abs(target - q0))) / 0.025),
            math.ceil(duration / 0.02),
        )
        for fraction in np.linspace(0, 1, count + 1):
            moment = now + fraction * duration
            self.scratch.qpos[arm.qpos] = q0 + (target - q0) * _min_jerk(fraction)
            for segment in others:
                span = max(segment.t_end - segment.t_start, 1e-9)
                blend = _min_jerk(min(1.0, max(0.0, (moment - segment.t_start) / span)))
                q = segment.q_start + (segment.q_end - segment.q_start) * blend
                if segment.kind == "hinge":
                    self.scratch.qpos[self._hinge_qpos] = q[0]
                else:
                    self.scratch.qpos[self.arms[segment.arm_id].qpos] = q
            if grips:
                mujoco.mj_kinematics(self.model, self.scratch)
                for arm_id, (relative_position, relative_rotation) in grips.items():
                    runtime = self.arms[arm_id]
                    rotation = self.scratch.site_xmat[runtime.site_id].reshape(3, 3)
                    tool_qpos = self.scratch.joint(f"free_{runtime.held_tool}").qpos
                    tool_qpos[:3] = (
                        self.scratch.site_xpos[runtime.site_id] + rotation @ relative_position
                    )
                    mujoco.mju_mat2Quat(tool_qpos[3:], (rotation @ relative_rotation).ravel())
            mujoco.mj_forward(self.model, self.scratch)
            self.assert_safe_contacts(self.scratch)
            self._check_handoff_wall(arm)
        self.checked_segments += 1

    def _settle_task(self, seconds: float, notify: bool = True) -> Task:
        for _ in range(math.ceil(seconds / self.model.opt.timestep)):
            yield notify

    def settle(self, seconds: float, *, notify: bool = True) -> None:
        self.run_task(self._settle_task(seconds, notify))

    def hold_position(self) -> None:
        for arm in self.arms.values():
            self.data.ctrl[arm.ctrl] = self.data.qpos[arm.qpos]
        if self.awareness and self._hinge_ctrl is not None:
            self.data.ctrl[self._hinge_ctrl] = self.data.qpos[self._hinge_qpos]

    def tool_pose(self, tool_id: str) -> tuple[np.ndarray, float]:
        body = self.data.body(tool_id)
        matrix = body.xmat.reshape(3, 3)
        return body.xpos.copy(), float(math.atan2(matrix[1, 0], matrix[0, 0]))

    def _begin_segment(
        self, arm_id: str, steps: int, q_start: np.ndarray, q_end: np.ndarray, kind: str = "arm"
    ) -> MotionSegment:
        now = float(self.data.time)
        segment = MotionSegment(
            arm_id,
            now,
            now + steps * self.model.opt.timestep,
            np.array(q_start, dtype=float),
            np.array(q_end, dtype=float),
            kind,
        )
        self.active_segments[arm_id] = segment
        return segment

    def _end_segment(self, segment: MotionSegment) -> None:
        segment.t_end = float(self.data.time)
        self.segments.append(segment)
        if self.active_segments.get(segment.arm_id) is segment:
            del self.active_segments[segment.arm_id]

    def motion_intervals(self) -> dict[str, list[list[float]]]:
        """Per arm, merged simulated-time spans during which that arm was servoing."""
        if self.awareness:
            return {
                aid: [span.copy() for span in spans] for aid, spans in self.awareness.moving.items()
            }
        merged: dict[str, list[list[float]]] = {arm_id: [] for arm_id in self.arms}
        for segment in sorted(self.segments, key=lambda item: (item.arm_id, item.t_start)):
            spans = merged[segment.arm_id]
            if spans and segment.t_start <= spans[-1][1] + 1e-9:
                spans[-1][1] = max(spans[-1][1], segment.t_end)
            else:
                spans.append([segment.t_start, segment.t_end])
        return merged

    # ---------------------------------------------------------- verification

    def _supported_by(self, tool_id: str, support_body: str) -> bool:
        body_id = self.model.body(tool_id).id
        rack_id = self.model.body(support_body).id
        contacts = self.data.contact
        a = self.model.geom_bodyid[contacts.geom1]
        b = self.model.geom_bodyid[contacts.geom2]
        return bool(
            np.any(
                (((a == body_id) & (b == rack_id)) | ((a == rack_id) & (b == body_id)))
                & (contacts.dist < 0.001)
            )
        )

    def verify_tool_location(self, tool_id: str) -> bool:
        holder = self.manifest.holder_for(tool_id)
        if any(arm.held_tool == tool_id for arm in self.arms.values()):
            return False
        position, yaw = self.tool_pose(tool_id)
        velocity = self.data.joint(f"free_{tool_id}").qvel
        matrix = self.data.body(tool_id).xmat.reshape(3, 3)
        if holder.kind is StorageKind.WALL_PEG:
            # A hung ring may rest anywhere along the 75 mm peg, so y is checked against
            # the peg span (PEG_Y +/- 0.040), not a point; x and z pin the hang.
            aligned = (
                abs(position[0] - holder.position[0]) < 0.013
                and abs(position[1] - holder.position[1]) < 0.040
                and abs(position[2] - holder.position[2]) < 0.008
                and abs(matrix[1, 2]) > 0.95  # tool thickness axis parallel to the wall normal
                and abs(matrix[2, 0]) > 0.90  # tool length axis vertical (ring up)
            )
        elif holder.kind is StorageKind.RAIL_POST:
            aligned = (
                np.linalg.norm(position[:2] - np.array(holder.position[:2])) < 0.010
                and abs(position[2] - holder.position[2]) < 0.006
                and matrix[2, 2] > 0.98  # socket axis vertical
            )
        else:
            angle = abs(math.atan2(math.sin(yaw - holder.yaw), math.cos(yaw - holder.yaw)))
            aligned = (
                np.linalg.norm(position[:2] - np.array(holder.position[:2])) < 0.013
                and abs(position[2] - holder.position[2]) < 0.004
                and angle < 0.12
                and matrix[2, 2] > 0.98
            )
        # Most scattered tools fail the pose check. Avoid inspecting their supporting
        # contacts at all, and use the vector contact arrays for those that qualify.
        return bool(
            aligned
            and np.linalg.norm(velocity[:3]) < 0.015
            and np.linalg.norm(velocity[3:]) < 0.10
            and self._supported_by(tool_id, holder.support_body)
        )

    def verify_complete(self) -> bool:
        return all(arm.held_tool is None for arm in self.arms.values()) and all(
            self.verify_tool_location(tool.id) for tool in self.manifest.tools
        )

    # ------------------------------------------------------------ observation

    def observe(self, *, commit: bool | str = True) -> WorkspaceState:
        """Observe the world; displays and recorders must pass ``commit=False``.

        A grasp without two finger contacts is reported as not held. Committing also drops
        it from the arm's bookkeeping, which collision preflight relies on, so only the
        skill layer commits, at action boundaries. A display polling at wall-clock times
        once caught a transient one-finger contact mid-transfer and failed a run that
        passes headless (scene 001, seed 8). With two arms, one arm's action boundary is an
        arbitrary moment for the other, so ``commit`` may name the one arm to update.
        """
        held: dict[str, str | None] = {}
        for arm_id, arm in self.arms.items():
            held_tool = arm.held_tool
            if held_tool and (
                len(self.finger_contacts(held_tool)) != 2
                # 35 mm, or the measured off-centre grip distance plus 20 mm of slip
                or np.linalg.norm(self.tool_pose(held_tool)[0] - self.tcp(arm_id))
                > max(0.035, arm.grip_distance + 0.02)
            ):
                held_tool = None
            if commit is True or commit == arm_id:
                arm.held_tool = held_tool
            held[arm_id] = held_tool
        if commit is True or commit == "arm1":
            self.held_tool = held.get("arm1")
        blockers = self._blockers() if self.profile_name == "clutter" else {}
        staged = self._pad_occupancy(held)
        tools = []
        for tool in self.manifest.tools:
            position, yaw = self.tool_pose(tool.id)
            speed = float(np.linalg.norm(self.data.joint(f"free_{tool.id}").qvel[:3]))
            tools.append(
                ToolState(
                    id=tool.id,
                    kind=tool.kind.value,
                    size_label=tool.size_label,
                    size_mm=tool.size_mm,
                    home_holder=tool.home_holder,
                    position=tuple(float(p) for p in position),
                    yaw=yaw,
                    speed=speed,
                    stored=self.verify_tool_location(tool.id),
                    held=any(value == tool.id for value in held.values()),
                    blocked_by=tuple(blockers.get(tool.id, ())),
                    staged=staged.get(tool.id),
                )
            )
        return WorkspaceState(
            seed=self.seed,
            simulation_time=float(self.data.time),
            tools=tuple(tools),
            held=held,
            arm_states=self.arm_states(),
            pad=(
                {
                    spot.id: next((t for t, s in staged.items() if s == spot.id), None)
                    for spot in self.manifest.pad.spots
                }
                if self.manifest.pad
                else {}
            ),
        )

    def _blockers(self) -> dict[str, tuple[str, ...]]:
        """Geometric sifting observation: which tools overlap a misplaced tool's corridor."""
        states = {}
        polygons: dict[str, np.ndarray] = {}
        for tool in self.manifest.tools:
            position, yaw = self.tool_pose(tool.id)
            if position[2] > 0.03:  # stored on a wall peg or held high: not part of piles
                continue
            states[tool.id] = (position, yaw)
            polygons[tool.id] = footprint(tool, position[0], position[1], yaw, clearance=0.003)
        result: dict[str, tuple[str, ...]] = {}
        for tool in self.manifest.tools:
            position, yaw = states.get(tool.id, (None, None))
            if position is None:
                continue
            corridor = footprint(tool, position[0], position[1], yaw, clearance=0.008)
            result[tool.id] = tuple(
                other
                for other, polygon in polygons.items()
                if other != tool.id and overlaps(corridor, polygon)
            )
        return result

    # -------------------------------------------------------------------- IK

    def solve_ik(
        self,
        position: np.ndarray,
        yaw: float | None = 0.0,
        arm_id: str | None = None,
        start: np.ndarray | None = None,
        rotation: np.ndarray | None = None,
        *,
        allow_fallback: bool = True,
    ) -> np.ndarray:
        arm = self.arms[arm_id] if arm_id else self.arm1
        position = np.asarray(position, dtype=float)
        target = rotation if rotation is not None else down_rotation(yaw or 0.0)
        if not np.isfinite(position).all() or not np.isfinite(target).all():
            raise MotionError("Non-finite pose rejected.")
        (x0, x1), (y0, y1), (z0, z1) = arm.spec.workspace
        if not (x0 <= position[0] <= x1 and y0 <= position[1] <= y1 and z0 <= position[2] <= z1):
            raise MotionError(f"Pose outside the validated workspace: {position.tolist()}")
        self.scratch.qpos[:] = self.data.qpos
        jacp = np.zeros((3, self.model.nv))
        jacr = np.zeros((3, self.model.nv))
        seeds = [self.data.qpos[arm.qpos] if start is None else start]
        if not np.allclose(seeds[0], HOME):
            seeds.append(HOME)
        # Last resort: HOME turned to face the target. Poses behind or beside the base
        # (measured in scene 002) converge only from this seed; it is tried after the
        # others so every pose they already solved keeps its solution.
        base = self.data.body(f"{arm.spec.prefix}link0")
        local = base.xmat.reshape(3, 3).T @ (position - base.xpos)
        aimed = HOME.copy()
        aimed[0] = np.clip(
            math.atan2(local[1], local[0]), arm.limits[0, 0] + 0.015, arm.limits[0, 1] - 0.015
        )
        if not any(np.allclose(aimed, seed) for seed in seeds):
            seeds.append(aimed)
        # Exhaust all weighted seeds before a single uniform pass. This changes only
        # scratch IK, never a rejected collision, live command, or verification.
        attempts = [(self.controller, seed) for seed in seeds]
        if self.controller == "attention" and allow_fallback:
            attempts.extend(("baseline", seed) for seed in seeds)
        for solver, seed in attempts:
            q = seed.copy()
            for _ in range(250):
                self.scratch.qpos[arm.qpos] = q
                mujoco.mj_kinematics(self.model, self.scratch)
                mujoco.mj_comPos(self.model, self.scratch)
                error_p = position - self.scratch.site_xpos[arm.site_id]
                error_r = rotation_error(target, self.scratch.site_xmat[arm.site_id].reshape(3, 3))
                if np.linalg.norm(error_p) < 0.0004 and np.linalg.norm(error_r) < 0.003:
                    if solver != self.controller:
                        self.ik_fallbacks += 1
                    return q
                mujoco.mj_jacSite(self.model, self.scratch, jacp, jacr, arm.site_id)
                jac = np.vstack((jacp[:, arm.dofs], jacr[:, arm.dofs] * 0.4))
                error = np.r_[error_p, error_r * 0.4]
                if solver == "attention":
                    update = attention_step(jac, error)
                else:
                    update = jac.T @ np.linalg.solve(jac @ jac.T + np.eye(6) * 0.0004, error)
                update *= min(1.0, 0.12 / max(float(np.max(np.abs(update))), 1e-9))
                q = np.clip(q + update, arm.limits[:, 0] + 0.015, arm.limits[:, 1] - 0.015)
        raise MotionError(f"No legal IK solution for {position.round(4).tolist()}")

    # --------------------------------------------------------------- contacts

    def finger_contacts(self, tool_id: str) -> set[int]:
        body_id = self.model.body(tool_id).id
        contacts = self.data.contact
        a = self.model.geom_bodyid[contacts.geom1]
        b = self.model.geom_bodyid[contacts.geom2]
        touching = contacts.dist < 0.0005
        return set(b[touching & (a == body_id) & self.finger_mask[b]].tolist()) | set(
            a[touching & (b == body_id) & self.finger_mask[a]].tolist()
        )

    def assert_safe_contacts(self, data: mujoco.MjData) -> None:
        """Reject unintended robot contacts and carried-tool strikes on other tools.

        Modeled mounts are excluded in MJCF.
        """
        if self.awareness:
            if data is self.data:
                self.awareness.check_contacts()
                return
            contacts = [
                c
                for c in self.awareness.contacts(data)
                if not self.awareness.allowed_recovery_contact(c)
            ]
            if contacts:
                raise MotionError(
                    f"Unintended collision rejected: {' / '.join(contacts[0]['pair'])} "
                    f"during {self.phase}."
                )
            return
        if data.ncon == 0:
            return
        contacts = data.contact
        a = self.model.geom_bodyid[contacts.geom1]
        b = self.model.geom_bodyid[contacts.geom2]
        penetrating = contacts.dist < -0.0005
        invalid = (self.robot_mask[a] | self.robot_mask[b]) & penetrating
        held = [self.model.body(arm.held_tool).id for arm in self.arms.values() if arm.held_tool]
        if held:
            # A carried tool must not strike other tools: a level carried to the tray set a hung
            # wrench swinging into its neighbour, which never settled (seed 1, wrench_m9).
            carried_a, carried_b = np.isin(a, held), np.isin(b, held)
            invalid |= (
                (carried_a & self.tool_mask[b]) | (carried_b & self.tool_mask[a])
            ) & penetrating
        intended_tools = {arm.contact_tool for arm in self.arms.values() if arm.contact_tool}
        if intended_tools:
            keep = np.zeros(len(a), dtype=bool)
            for tool_id in intended_tools:
                tool = self.model.body(tool_id).id
                keep |= ((a == tool) & self.finger_mask[b]) | ((b == tool) & self.finger_mask[a])
            invalid &= ~keep
        if invalid.any():
            index = int(np.flatnonzero(invalid)[0])
            pair = f"{self.model.body(int(a[index])).name} / {self.model.body(int(b[index])).name}"
            raise MotionError(f"Unintended collision rejected: {pair} during {self.phase}.")

    # ----------------------------------------------------------------- motion

    def preflight(
        self, arm: ArmRuntime, q0: np.ndarray, target: np.ndarray, steps: int | None = None
    ) -> None:
        """Check a swept joint path against the currently observed world on scratch data.

        While another arm is mid-motion, the path is checked on a shared timeline against
        that arm's in-flight segment instead of its current, frozen pose.
        """
        others = [s for arm_id, s in self.active_segments.items() if arm_id != arm.spec.id]
        if self.awareness and not self.awareness.recovering:
            published = {s.arm_id: s for s in others}
            for aid, intent in self.awareness.intents.items():
                if aid != arm.spec.id and self.awareness.priority(aid) > self.awareness.priority(
                    arm.spec.id
                ):
                    published[aid] = intent
            others = list(published.values())
        if steps is not None and others:
            self._synchronized_preflight(arm, q0, target, steps, others)
            return
        self.scratch.qpos[:] = self.data.qpos
        self.scratch.qvel[:] = 0
        self.scratch.ctrl[:] = self.data.ctrl
        if self._hinge_qpos is not None:
            self.scratch.qpos[self._hinge_qpos] = self.data.qpos[self._hinge_qpos]
        relative_position = relative_rotation = None
        if arm.held_tool:
            rotation = self.data.site_xmat[arm.site_id].reshape(3, 3)
            held = self.data.body(arm.held_tool)
            relative_position = rotation.T @ (held.xpos - self.data.site_xpos[arm.site_id])
            relative_rotation = rotation.T @ held.xmat.reshape(3, 3)
        count = max(12, math.ceil(float(np.max(np.abs(target - q0))) / 0.025))
        for blend in np.linspace(0, 1, count + 1):
            self.scratch.qpos[arm.qpos] = q0 + (target - q0) * blend
            if arm.held_tool:
                mujoco.mj_kinematics(self.model, self.scratch)
                rotation = self.scratch.site_xmat[arm.site_id].reshape(3, 3)
                tool_qpos = self.scratch.joint(f"free_{arm.held_tool}").qpos
                tool_qpos[:3] = self.scratch.site_xpos[arm.site_id] + rotation @ relative_position
                mujoco.mju_mat2Quat(tool_qpos[3:], (rotation @ relative_rotation).ravel())
            mujoco.mj_forward(self.model, self.scratch)
            self.assert_safe_contacts(self.scratch)
            self._check_handoff_wall(arm)
        self.checked_segments += 1

    def move_task(
        self,
        position,
        yaw: float | None = 0.0,
        *,
        arm_id: str | None = None,
        duration: float | None = None,
        rotation: np.ndarray | None = None,
        transit: bool = True,
    ) -> Task:
        arm = self.arms[arm_id] if arm_id else self.arm1
        if arm.state != ARM_WORKING:
            raise MotionError(f"{arm.spec.id} is {arm.state}; deploy it before tasking it.")
        destination = np.asarray(position, dtype=float)
        yield from self._acquire_zone_task(arm, destination)
        waited = 0.0
        transited = False
        while True:
            q0 = self.data.qpos[arm.qpos].copy()
            target = self.solve_ik(destination, yaw, arm.spec.id, q0, rotation=rotation)
            delta = float(np.max(np.abs(target - q0)))
            seconds = max(
                0.65 if duration is None else duration,
                delta * 1.875 / 1.2,
                math.sqrt(delta * 5.78 / 6.0),
            )
            steps = math.ceil(seconds / self.model.opt.timestep)
            if self.awareness:
                self.awareness.intents[arm.spec.id] = MotionSegment(
                    arm.spec.id,
                    float(self.data.time),
                    float(self.data.time) + seconds,
                    q0.copy(),
                    target.copy(),
                )
                yield True  # publish before either worker starts its proposed motion
            try:
                self.preflight(arm, q0, target, steps)
                break
            except MotionError as exc:
                if self.awareness:
                    self.awareness.waiting(arm.spec.id, str(exc))
                if self._other_arm_moving(arm.spec.id) and waited < MAX_CONFLICT_WAIT:
                    # The other arm's in-flight motion blocks this path: wait, re-plan.
                    yield from self._settle_task(0.1)
                    waited += 0.1
                    continue
                if transited or not transit or self.manifest.shared_zone is None:
                    raise
                # A direct joint-space sweep would clip storage (a wall peg, the wall end):
                # tuck close to the base, turn toward the destination, and plan again.
                transited = True
                yield from self._transit_task(arm, destination)
        segment = self._begin_segment(arm.spec.id, steps, q0, target)
        yield from self._drive_segment_task(segment, steps)
        self._end_segment(segment)
        yield from self._settle_task(0.15)
        if np.linalg.norm(self.tcp(arm.spec.id) - destination) > 0.008:
            # A loaded arm at full reach can finish just outside tolerance (8.5 mm, arm 2
            # carrying wrench_m15 to the pad, seed 1): let it settle, then make one measured,
            # preflighted correction before failing honestly.
            yield from self._settle_task(0.3)
            error = destination - self.tcp(arm.spec.id)
            if 0.008 < float(np.linalg.norm(error)) < 0.025:
                corrected = self.solve_ik(
                    destination + error,
                    yaw,
                    arm.spec.id,
                    self.data.qpos[arm.qpos].copy(),
                    rotation=rotation,
                )
                yield from self._servo_task(arm, corrected, 0.6)
                yield from self._settle_task(0.15)
        if np.linalg.norm(self.tcp(arm.spec.id) - destination) > 0.008:
            raise MotionError(
                f"Motion did not reach target: {self.tcp(arm.spec.id)} vs {destination}"
            )
        self._release_zone(arm)

    def move(
        self,
        position,
        yaw: float | None = 0.0,
        *,
        arm_id: str | None = None,
        duration: float | None = None,
        rotation: np.ndarray | None = None,
    ) -> None:
        self.run_task(
            self.move_task(position, yaw, arm_id=arm_id, duration=duration, rotation=rotation)
        )

    def _servo_task(self, arm: ArmRuntime, target: np.ndarray, seconds: float) -> Task:
        q0 = self.data.qpos[arm.qpos].copy()
        steps = math.ceil(seconds / self.model.opt.timestep)
        self.preflight(arm, q0, target, steps)
        segment = self._begin_segment(arm.spec.id, steps, q0, target)
        yield from self._drive_segment_task(segment, steps)
        self._end_segment(segment)

    def _drive_segment_task(self, segment, steps) -> Task:
        arm = self.arms[segment.arm_id]
        progress = 0.0
        duration = steps * self.model.opt.timestep
        if self.awareness:
            self.awareness.intents[segment.arm_id] = segment
        for i in range(steps) if not self.awareness else iter(int, 1):
            if not self.awareness:
                progress = (i + 1) / steps  # exact scene-001 arithmetic and step order
            else:
                scale = self.awareness.speed(segment, progress, duration)
                progress = min(1.0, progress + scale / steps)
                self.awareness.note_motion(segment.arm_id, scale > 0)
                # Retiming retains the same geometric curve; forecasts see the delay.
                segment.t_start = float(self.data.time) - progress * duration
                segment.t_end = segment.t_start + duration
            blend = progress**3 * (10 - 15 * progress + 6 * progress * progress)
            target = segment.q_start + (segment.q_end - segment.q_start) * blend
            if segment.kind == "hinge":
                self.data.ctrl[self._hinge_ctrl] = target[0]
            else:
                self.data.ctrl[arm.ctrl] = target
            yield True
            if progress >= 1.0:
                break
        if self.awareness:
            self.awareness.intents.pop(segment.arm_id, None)
            self.awareness.episode(segment.arm_id, "moving")

    def _servo_joints(self, arm: ArmRuntime, target: np.ndarray, seconds: float) -> None:
        self.run_task(self._servo_task(arm, target, seconds))

    # ------------------------------------------------------------ grasp/place

    def can_pick(self, tool_id: str, arm_id: str) -> bool:
        """Whether an arm can reach a tool's hover and grasp poses (scratch IK, cached).

        A stowed arm is judged by distance from its declared working base instead, since
        IK from the stowed mount frame says nothing about its deployed reach.
        """
        arm = self.arms[arm_id]
        position, yaw = self.tool_pose(tool_id)
        (x0, x1), (y0, y1), _ = arm.spec.workspace
        if not (x0 <= position[0] <= x1 and y0 <= position[1] <= y1):
            return False
        if not -0.002 < position[2] < 0.05:
            # Same bound as the pick precondition: only resting tools are picked. A hung
            # wrench that failed one verification sample was chosen for a pick (seed 7).
            return False
        if arm.state != ARM_WORKING:
            base = np.array(arm.spec.base[:2])
            return bool(np.linalg.norm(position[:2] - base) <= 0.80)
        key = (tool_id, arm_id, round(float(position[0]), 3), round(float(position[1]), 3))
        if key not in self._reach_cache:
            hover = [position[0], position[1], max(0.24, position[2] + 0.16)]
            grasp = [position[0], position[1], position[2] + 0.007]
            first = (yaw + math.pi / 2) % math.pi - math.pi / 2
            yaws = (first, first + math.pi, first + math.pi / 2, first - math.pi / 2)
            reachable = False
            for candidate in yaws:
                try:
                    for waypoint in (hover, grasp):
                        self.solve_ik(waypoint, candidate, arm_id)
                except MotionError:
                    continue
                reachable = True
                break
            self._reach_cache[key] = reachable
        return self._reach_cache[key]

    def _pad_occupancy(self, held: dict[str, str | None]) -> dict[str, str]:
        """Tools resting on the handoff pad, by nearest spot (any tool there occupies it)."""
        pad = self.manifest.pad
        if pad is None:
            return {}
        holding = {tool for tool in held.values() if tool}
        occupancy: dict[str, str] = {}
        for tool in self.manifest.tools:
            if tool.id in holding:
                continue
            position, _ = self.tool_pose(tool.id)
            for spot in pad.spots:
                if (
                    abs(position[0] - spot.position[0]) < 0.08
                    and abs(position[1] - spot.position[1]) < 0.17
                    and position[2] < spot.position[2] + 0.06
                    and self._supported_by(tool.id, pad.body)
                ):
                    occupancy[tool.id] = spot.id
                    break
        return occupancy

    def verify_staged(self, tool_id: str, spot_id: str) -> bool:
        """The tool rests, still, on the pad at the named spot (staged is never stored)."""
        pad = self.manifest.pad
        spot = next((s for s in pad.spots if s.id == spot_id), None) if pad else None
        if spot is None or any(arm.held_tool == tool_id for arm in self.arms.values()):
            return False
        position, _ = self.tool_pose(tool_id)
        matrix = self.data.body(tool_id).xmat.reshape(3, 3)
        velocity = self.data.joint(f"free_{tool_id}").qvel
        return bool(
            np.linalg.norm(position[:2] - np.array(spot.position[:2])) <= 0.020
            and matrix[2, 2] > 0.98
            and np.linalg.norm(velocity[:3]) < 0.015
            and np.linalg.norm(velocity[3:]) < 0.10
            and self._supported_by(tool_id, pad.body)
        )

    def stage_task(self, tool_id: str, spot_id: str) -> Task:
        """Set a held tool down on a handoff pad spot, verify it, then back out of the pad."""
        pad = self.manifest.pad
        spot = next((s for s in pad.spots if s.id == spot_id), None) if pad else None
        if spot is None:
            raise MotionError(f"Unknown staging spot: {spot_id}")
        arm = next((a for a in self.arms.values() if a.held_tool == tool_id), None)
        if arm is None:
            raise MotionError(f"No gripper is holding {tool_id}.")
        spec = self.manifest.tool(tool_id)
        position, _ = self.tool_pose(tool_id)
        tcp_rot = self.data.site_xmat[arm.site_id].reshape(3, 3)
        offset = tcp_rot.T @ (position - self.data.site_xpos[arm.site_id])
        center = np.array([*spot.position[:2], spot.position[2] + rest_half_height(spec)])
        if spec.kind.value.startswith("socket"):
            yaws = (0.0, math.pi / 2)
        else:  # the gripper x axis runs along the tool: lay it along the spot heading
            yaws = (spot.yaw, spot.yaw + math.pi)
        place_yaw = yaws[0]
        for yaw in yaws:
            candidate = center - down_rotation(yaw) @ offset
            try:
                self.solve_ik([candidate[0], candidate[1], 0.24], yaw, arm.spec.id)
                self.solve_ik(candidate, yaw, arm.spec.id)
            except MotionError:
                continue
            place_yaw = yaw
            break
        target = center - down_rotation(place_yaw) @ offset
        hover_z = max(0.24, target[2] + 0.13)
        self._set_phase(arm.spec.id, f"Hand off {tool_id}")
        yield from self.move_task([target[0], target[1], hover_z], place_yaw, arm_id=arm.spec.id)
        if len(self.finger_contacts(tool_id)) != 2:
            raise MotionError(f"Grasp lost carrying {tool_id} to the handoff pad.")
        # A socket was released 31 mm off its spot: correct the measured xy first.
        yield from self._align_over_post_task(arm, tool_id, spot, target, place_yaw, 0.004)
        if spec.kind.value.startswith("socket"):
            # Rest the socket's weight on the pad before opening: released 2 mm above
            # it, a socket rode away on one opening finger (31 mm, seed 0 socket_m10).
            # Gripped at its centre, a socket needs no press: pressing 3 mm into the pad drove the
            # fingertips into it (seed 0). Set it down just touching.
            target[2] += 0.0005
        else:  # flat tools: the fingertips reach below the tool, so stop just above
            target[2] += 0.002
        yield from self.move_task(target, place_yaw, arm_id=arm.spec.id, duration=1.4)
        yield from self._settle_task(0.2)
        self.data.ctrl[arm.grip_ctrl] = 255
        yield from self._settle_task(0.45)
        arm.held_tool = None
        yield from self.move_task(
            [target[0], target[1], hover_z], place_yaw, arm_id=arm.spec.id, duration=1.0
        )
        yield from self._settle_task(0.3)
        for _ in range(30):
            if self.verify_staged(tool_id, spot_id):
                break
            yield from self._settle_task(0.05)
        if not self.verify_staged(tool_id, spot_id):
            raise MotionError(
                f"{tool_id} did not come to rest on {spot_id}: {self.tool_pose(tool_id)}"
            )
        arm.contact_tool = None
        # Back out of the shared band so the other arm may come and collect.
        # Clear of the leased area, so the lease is released: retreating to x 0.50 left
        # arm 1 idle on the area's edge holding it, and arm 2 never collected (seed 0, 36/37).
        zone = self.manifest.shared_zone
        retreat_x = (
            zone[0] - LEASE_MARGIN - 0.08
            if arm.spec.base[0] < spot.position[0]
            else zone[1] + LEASE_MARGIN + 0.08
        )
        yield from self.move_task(
            [retreat_x, spot.position[1] * 0.5, 0.30], place_yaw, arm_id=arm.spec.id, duration=1.0
        )
        self._clear_phase(arm.spec.id)

    def _on_arm_bench(self, arm: ArmRuntime, point) -> bool:
        """Whether a set-down point lies in one of the arm's spawn zones (all on the bench).

        Reach alone allowed arm 2 to set socket_m8 aside at x 1.89, beyond the bench edge;
        it fell off the table (seed 0).
        """
        for zone in self.manifest.scatter.zones:
            if zone.arm_id != arm.spec.id:
                continue
            if zone.x[0] <= point[0] <= zone.x[1] and zone.y[0] <= point[1] <= zone.y[1]:
                return True
        return False

    def _overlaps_keep_out(self, point, radius: float) -> bool:
        """Whether a tool footprint around a bench point reaches a declared keep-out area."""
        for zone in self.manifest.scatter.zones:
            for x0, x1, y0, y1 in zone.forbidden:
                if x0 - radius < point[0] < x1 + radius and y0 - radius < point[1] < y1 + radius:
                    return True
        return False

    def set_aside_task(self, tool_id: str) -> Task:
        """Put a held tool down on a clear bench spot so its arm can work on something else.

        A held tool whose placement kept failing was retried until the blocker bound ended
        the run; setting it down frees the arm and leaves the tool pickable later.
        """
        arm = next((a for a in self.arms.values() if a.held_tool == tool_id), None)
        if arm is None:
            raise MotionError(f"No gripper is holding {tool_id}.")
        spot, yaw = self._regrasp_spot(arm, self.manifest.tool(tool_id), reversible=False)
        self._set_phase(arm.spec.id, f"Set aside {tool_id}")
        yield from self.park_task(tool_id, rest=spot, place_yaw=yaw)

    def _grip_lift(self, tool_id: str) -> float:
        """Grip height above a tool's centre: flat tools 7 mm; sockets at their centre (scene 002).

        Gripped 6-7 mm above centre, a socket's top rim sat against the fingertip: on release the
        opening finger dragged socket_m8 28 mm off its pad spot and carried it up with the hand
        (seed 0). At the centre the fingertips stay below the rim and clear of the bench.
        """
        if self.awareness is not None and self.manifest.tool(tool_id).kind.value.startswith(
            "socket"
        ):
            return 0.0
        return 0.007

    def _grasp_candidates(self, tool_id: str, position, grasp_yaw: float):
        """Alternative grips for a scene-002 pick, most natural first.

        One fixed grip left wrenches beside the handoff pad and other tools unpickable: the open
        fingers closed into the obstacle on every retry. Slide the grip along the handle and turn
        the wrist; sockets turn about their own axis.
        """
        spec = self.manifest.tool(tool_id)
        axis = self.data.body(tool_id).xmat.reshape(3, 3)[:, 0]
        if spec.kind.value.startswith("socket"):
            offsets, turns = (0.0,), (0.0, math.pi / 2, math.pi / 4, -math.pi / 4)
        else:
            offsets = (0.0, 0.02, -0.02, 0.04, -0.04)
            turns = tuple(math.radians(d) for d in (0.0, 15.0, -15.0, 30.0, -30.0))
        ranked = sorted(
            ((abs(o) * 10 + abs(t), o, t) for o in offsets for t in turns), key=lambda r: r[0]
        )
        return [(o, t, np.asarray(position) + axis * o, grasp_yaw + t) for _, o, t in ranked]

    def _pose_key(self, tool_id: str) -> tuple:
        (x, y, _), yaw = self.tool_pose(tool_id)
        return (round(float(x), 2), round(float(y), 2), round(math.degrees(yaw) / 5.0))

    def _grasp_blocker(self, arm: ArmRuntime, tool_id: str, point, yaw: float) -> str | None:
        """Why a grip is blocked, or None: no IK, or open fingers touching anything but the tool
        and the bench (another tool, the pad, storage, the wall). Scratch data only."""
        try:
            self.solve_ik([point[0], point[1], max(0.24, point[2] + 0.16)], yaw, arm.spec.id)
            grasp_q = self.solve_ik(
                [point[0], point[1], point[2] + self._grip_lift(tool_id)], yaw, arm.spec.id
            )
        except MotionError as exc:
            return f"no IK ({exc})"
        scratch = self.scratch
        scratch.qpos[:] = self.data.qpos
        scratch.qvel[:] = 0
        scratch.qpos[arm.qpos] = grasp_q
        for joint in arm.finger_joints:
            scratch.joint(joint).qpos[0] = 0.04
        mujoco.mj_forward(self.model, scratch)
        if scratch.ncon == 0:
            return None
        allowed = {self.model.body(tool_id).id, self.model.body("workbench").id}
        first = self.model.geom_bodyid[scratch.contact.geom1]
        second = self.model.geom_bodyid[scratch.contact.geom2]
        for index in np.flatnonzero(scratch.contact.dist < -0.0005):
            a, b = int(first[index]), int(second[index])
            if self.robot_mask[a] == self.robot_mask[b]:
                continue  # arm-arm clearance belongs to awareness; tool-tool is not ours
            other = b if self.robot_mask[a] else a
            if other not in allowed:
                return f"{self.model.body(a).name} / {self.model.body(b).name}"
        return None

    def _reachable_yaw(self, arm: ArmRuntime, waypoints, yaws) -> float:
        """First wrist yaw whose IK solves every waypoint (scratch data only).

        A parallel gripper grasps identically at yaw and yaw + pi, but the solver may
        converge for only one. A scene-002 reachability sweep failed up to 21% of pick
        poses per distance band and every one solved at yaw + pi. If none solves, the
        first yaw is returned so move() raises the honest IK error.
        """
        for yaw in yaws:
            try:
                for waypoint in waypoints:
                    self.solve_ik(waypoint, yaw, arm.spec.id)
            except MotionError:
                continue
            return yaw
        return yaws[0]

    def pick_task(self, tool_id: str, arm_id: str | None = None, *, regrasp: bool = True) -> Task:
        spec = self.manifest.tool(tool_id)
        arm = self.arms[arm_id or self.owning_arm_id(tool_id)]
        if arm.state != ARM_WORKING:
            raise MotionError(f"{arm.spec.id} is {arm.state}; deploy it before picking.")
        arm.contact_tool = tool_id
        position, yaw = self.tool_pose(tool_id)
        shift = grip_shift(spec, self.manifest.holder_for(tool_id))
        if shift:
            # The hang point sits toward the body's -x end; grip toward +x.
            position = position + self.data.body(tool_id).xmat.reshape(3, 3)[:, 0] * shift
        if spec.kind.value.startswith("socket"):
            # The parallel gripper closes along its local y: pick the world axis with
            # more free space so the open fingers never sweep a neighbouring tool.
            others = [
                (
                    abs(self.tool_pose(t.id)[0][0] - position[0]),
                    abs(self.tool_pose(t.id)[0][1] - position[1]),
                )
                for t in self.manifest.tools
                if t.id != tool_id
            ]
            near_x = min((dx for dx, _ in others), default=1.0)
            near_y = min((dy for _, dy in others), default=1.0)
            grasp_yaw = 0.0 if near_y >= near_x else math.pi / 2
        elif shift:
            # Grip with the gripper x axis along the tool's +x: the peg approach then needs
            # wrist rotation pi/2, which solved at every peg; the opposite grip solved at
            # only half of them (wrench_m16 failed IK at its hover, seed 7).
            grasp_yaw = math.remainder(yaw, math.tau)
        else:
            # The symmetric parallel gripper can approach either side of a handle.
            grasp_yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
        hover_z = max(0.24, position[2] + 0.16)
        hover = [position[0], position[1], hover_z]
        grasp = [position[0], position[1], position[2] + self._grip_lift(tool_id)]
        chosen = None
        if self.awareness is not None:
            memory = self._blocked_grasps.setdefault(tool_id, {})
            if memory.get("pose") != self._pose_key(tool_id):
                memory.clear()  # the tool moved: every grip deserves a fresh try
                memory.update(pose=self._pose_key(tool_id), tried=set())
            reasons = []
            # Every unflipped grip before any flipped one: a flipped grip reverses a wall-peg
            # tool in the hand, which then needs a regrasp (wrench_m12, seed 7).
            for flip in (0.0, math.pi):
                for offset, turn, point, yaw_ in self._grasp_candidates(
                    tool_id, position, grasp_yaw
                ):
                    key = (round(offset, 3), round(turn, 4), flip)
                    if key in memory["tried"]:
                        continue
                    reason = self._grasp_blocker(arm, tool_id, point, yaw_ + flip)
                    if reason is None:
                        chosen = (key, np.asarray(point), yaw_ + flip)
                        break
                    reasons.append(reason)
                if chosen:
                    break
            if chosen is None:
                raise MotionError(
                    f"No clear grip for {tool_id}: {len(reasons)} candidates blocked"
                    + (f" (first: {reasons[0]})" if reasons else " (all tried)")
                )
            _, position, grasp_yaw = chosen
            hover = [position[0], position[1], hover_z]
            grasp = [position[0], position[1], position[2] + self._grip_lift(tool_id)]
        else:
            grasp_yaw = self._reachable_yaw(arm, (hover, grasp), (grasp_yaw, grasp_yaw + math.pi))
        try:
            self._set_phase(arm.spec.id, f"Approach {tool_id}")
            self.data.ctrl[arm.grip_ctrl] = 255
            yield from self.move_task(hover, grasp_yaw, arm_id=arm.spec.id)
            self._set_phase(arm.spec.id, f"Grasp {tool_id}")
            yield from self.move_task(
                [position[0], position[1], position[2] + self._grip_lift(tool_id)],
                grasp_yaw,
                arm_id=arm.spec.id,
                duration=1.2,
            )
            self.data.ctrl[arm.grip_ctrl] = 0
            yield from self._settle_task(0.5)
            if len(self.finger_contacts(tool_id)) != 2:
                raise MotionError(f"Both fingers did not contact {tool_id}.")
            self._set_phase(arm.spec.id, f"Lift {tool_id}")
            yield from self.move_task(
                [position[0], position[1], hover_z], grasp_yaw, arm_id=arm.spec.id, duration=1.3
            )
            lifted, _ = self.tool_pose(tool_id)
            if lifted[2] < 0.17 or len(self.finger_contacts(tool_id)) != 2:
                raise MotionError(f"Physical lift failed for {tool_id}.")
        except MotionError:
            if chosen is not None:  # remember the grip that physically failed at this pose
                self._blocked_grasps[tool_id]["tried"].add(chosen[0])
            raise
        arm.held_tool = tool_id
        arm.grip_distance = float(np.linalg.norm(lifted - self.tcp(arm.spec.id)))
        self.grasp_evidence.append(
            {
                "tool_id": tool_id,
                "arm_id": arm.spec.id,
                "time": float(self.data.time),
                "height": float(lifted[2]),
                "finger_contacts": 2,
            }
        )
        if regrasp and shift and self._grip_reversed(arm, tool_id):
            yield from self._regrasp_task(arm, tool_id)
            return
        self._clear_phase(arm.spec.id)

    def _grip_reversed(self, arm: ArmRuntime, tool_id: str) -> bool:
        """Whether the gripper x axis points against the tool's +x (peg rotation 3pi/2)."""
        tool_axis = self.data.body(tool_id).xmat.reshape(3, 3)[:, 0]
        gripper_x = self.data.site_xmat[arm.site_id].reshape(3, 3)[:, 0]
        return float(tool_axis @ gripper_x) < 0.0

    def _regrasp_task(self, arm: ArmRuntime, tool_id: str) -> Task:
        """Turn a wall-peg tool round in the grip: set it down reversed, pick it up again.

        Gripped against its +x, a wrench needs wrist rotation 3pi/2 at the wall, which
        reaches only half the pegs. Where the other grip was out of reach (wrench_m14
        behind arm 1's base, seed 1; 1 of 39 metric picks swept) the arm regrasps.
        """
        spot, set_yaw = self._regrasp_spot(arm, self.manifest.tool(tool_id))
        self._set_phase(arm.spec.id, f"Regrasp {tool_id}")
        yield from self.park_task(tool_id, rest=spot, place_yaw=set_yaw)
        yield from self.pick_task(tool_id, arm.spec.id, regrasp=False)
        if self._grip_reversed(arm, tool_id):
            raise MotionError(f"Regrasp left {tool_id} reversed in the gripper.")

    def _regrasp_spot(
        self, arm: ArmRuntime, spec: ToolSpec, *, reversible: bool = True
    ) -> tuple[np.ndarray, float]:
        """A clear bench spot where the tool can be set down reversed and picked up again.

        Candidates lie on reach circles around the arm base, outside the leased area, clear
        of the wall standoff, storage, the pad, and resting tools; both grip yaws must solve
        IK at hover and grasp height (scratch data only).
        """
        base = np.array(arm.spec.base[:2])
        (x0, x1), (y0, y1), _ = arm.spec.workspace
        resting = [
            self.tool_pose(tool.id)[0][:2]
            for tool in self.manifest.tools
            if tool.id != spec.id and self.tool_pose(tool.id)[0][2] < 0.05
        ]
        keep_clear = [np.array(holder.position[:2]) for holder in self.manifest.holders]
        if self.manifest.pad is not None:
            keep_clear += [np.array(spot.position[:2]) for spot in self.manifest.pad.spots]
        rest_z = rest_half_height(spec) + 0.001
        # A set-aside needs one set-down yaw only; with both required, a crowded bench left no
        # spot and the retries ended seed 12 on the blocker bound.
        radii = (0.45, 0.40, 0.50) if reversible else (0.45, 0.40, 0.50, 0.35, 0.55)
        for radius in radii:
            for degrees in range(0, 360, 15):
                angle = math.radians(degrees)
                spot = base + radius * np.array([math.cos(angle), math.sin(angle)])
                if (
                    not (x0 < spot[0] < x1 and y0 < spot[1] < y1)
                    or spot[1] < -0.40
                    or self._in_shared_zone(spot)
                    or any(np.linalg.norm(spot - other) < 0.14 for other in resting)
                    or any(np.linalg.norm(spot - other) < 0.18 for other in keep_clear)
                    or self._overlaps_keep_out(spot, spec.length / 2 + 0.03)
                    or not self._on_arm_bench(arm, spot)
                ):
                    continue
                for set_yaw in (angle + math.pi / 2, angle - math.pi / 2):
                    set_yaw = math.remainder(set_yaw, math.tau)
                    heading = np.array([math.cos(set_yaw), math.sin(set_yaw)])
                    grip = spot - heading * PEG_GRASP_SHIFT
                    try:
                        flipped = math.remainder(set_yaw + math.pi, math.tau)
                        for yaw in (set_yaw, flipped) if reversible else (set_yaw,):
                            for height in (0.24, rest_z + 0.007):
                                self.solve_ik([grip[0], grip[1], height], yaw, arm.spec.id)
                    except MotionError:
                        continue
                    return np.array([spot[0], spot[1], rest_z]), set_yaw
        raise MotionError(f"No clear bench spot to regrasp {spec.id}.")

    def pick(self, tool_id: str, arm_id: str | None = None) -> None:
        self.run_task(self.pick_task(tool_id, arm_id))

    def _await_verified_task(self, tool_id: str, seconds: float = 1.5, hold: int = 1) -> Task:
        """Give a released tool time to come to rest, re-checking every 0.05 s.

        A hung wrench can still swing when first checked (0.039 m/s measured) and verify
        0.7 s later. With ``hold`` > 1 it must verify on that many consecutive samples: a
        swinging wrench verified at the still end of a swing, then failed the next check
        (wrench_m18, seed 7). A tool that never comes to rest still fails honestly.
        """
        steady = 0
        for _ in range(max(1, round(seconds / 0.05))):
            if self.verify_tool_location(tool_id):
                steady += 1
                if steady >= hold:
                    if self.awareness:
                        self.awareness._verified.add(tool_id)
                    return
            else:
                steady = 0
            yield from self._settle_task(0.05)

    def _align_over_post_task(
        self,
        arm: ArmRuntime,
        tool_id: str,
        holder: HolderSpec | StagingSpot,
        target: np.ndarray,
        yaw: float,
        tolerance: float = 0.001,
    ) -> Task:
        """Hold the socket just above its post and correct the measured xy before lowering.

        Arm-2 landing error (5.6 mm measured) exceeds the bore clearance, so the target is
        nudged by the socket's observed offset until it is within 1 mm (at most 4 tries).
        """
        error = np.zeros(2)
        for _ in range(4):
            above = target + np.array([0.0, 0.0, 0.018])
            yield from self.move_task(above, yaw, arm_id=arm.spec.id, duration=0.9)
            position, _ = self.tool_pose(tool_id)
            error = np.array(holder.position[:2]) - position[:2]
            if float(np.linalg.norm(error)) < tolerance:
                return
            target[:2] += error
        missed = float(np.linalg.norm(error)) * 1000
        raise MotionError(f"{tool_id} never aligned over {holder.id}: off by {missed:.1f} mm.")

    def place_task(self, tool_id: str, holder_id: str) -> Task:
        holder = self.manifest.holder(holder_id)
        arm = next((a for a in self.arms.values() if a.held_tool == tool_id), None)
        if arm is None:
            raise MotionError(f"No gripper is holding {tool_id}.")
        if holder.kind is StorageKind.WALL_PEG:
            yield from self._peg_task(arm, self.manifest.tool(tool_id), holder)
            return
        position, _ = self.tool_pose(tool_id)
        # Preserve the measured grasp offset instead of assuming a perfect attachment.
        tcp_rot = self.data.site_xmat[arm.site_id].reshape(3, 3)
        offset = tcp_rot.T @ (position - self.data.site_xpos[arm.site_id])
        if self.manifest.tool(tool_id).kind.value.startswith("socket"):
            place_yaw = 0.0
            hover_z = holder.position[2] + 0.13
        else:
            tool_axis = self.data.body(tool_id).xmat.reshape(3, 3)[:, 0]
            flipped = np.dot(tool_axis, tcp_rot[:, 0]) < 0
            place_yaw = math.pi if flipped else 0.0
            hover_z = 0.24
        target = np.array(holder.position) - down_rotation(place_yaw) @ offset
        self._set_phase(arm.spec.id, f"Transfer {tool_id}")
        yield from self.move_task([target[0], target[1], hover_z], place_yaw, arm_id=arm.spec.id)
        if len(self.finger_contacts(tool_id)) != 2:
            raise MotionError(f"Grasp lost during transfer of {tool_id}.")
        self._set_phase(arm.spec.id, f"Place {tool_id}")
        if holder.kind is StorageKind.RAIL_POST:
            yield from self._align_over_post_task(arm, tool_id, holder, target, place_yaw)
        target[2] += 0.002
        yield from self.move_task(target, place_yaw, arm_id=arm.spec.id, duration=1.4)
        self.data.ctrl[arm.grip_ctrl] = 255
        yield from self._settle_task(0.45)
        arm.held_tool = None
        self._set_phase(arm.spec.id, f"Verify {tool_id}")
        yield from self.move_task(
            [target[0], target[1], max(0.24, target[2] + 0.16)],
            place_yaw,
            arm_id=arm.spec.id,
            duration=1.0,
        )
        yield from self._settle_task(0.3)
        yield from self._await_verified_task(tool_id)
        if not self.verify_tool_location(tool_id):
            raise MotionError(
                f"Released tool did not settle into {holder_id}: {self.tool_pose(tool_id)}"
            )
        arm.contact_tool = None
        self._clear_phase(arm.spec.id)

    def place(self, tool_id: str, holder_id: str) -> None:
        self.run_task(self.place_task(tool_id, holder_id))

    def _peg_task(self, arm: ArmRuntime, spec: ToolSpec, holder: HolderSpec) -> Task:
        """Reorient to a horizontal approach and seat the ring onto its wall peg."""
        if self.awareness is not None and self._grip_reversed(arm, spec.id):
            # Reversed in the hand, half the pegs have no reachable approach: the hover failed
            # IK on eleven retries in a row (wrench_m12, seed 7). Turn the tool round first.
            yield from self._regrasp_task(arm, spec.id)
        position, _ = self.tool_pose(spec.id)
        tcp_rot = self.data.site_xmat[arm.site_id].reshape(3, 3)
        offset = tcp_rot.T @ (position - self.data.site_xpos[arm.site_id])
        tool_axis = self.data.body(spec.id).xmat.reshape(3, 3)[:, 0]
        axis_in_gripper = tcp_rot.T @ tool_axis
        # Choose the wrist yaw whose horizontal approach points the ring end up.
        place_yaw = math.atan2(axis_in_gripper[1], axis_in_gripper[0]) + math.pi / 2
        rotation = approach_rotation(place_yaw)
        hang_offset = spec.hang_offset
        if hang_offset <= 0:
            raise MotionError(f"{spec.id} declares no hang point; it cannot be pegged.")
        ring_offset = hang_offset
        ring_direction = rotation @ (-axis_in_gripper)
        ring_direction = ring_direction / np.linalg.norm(ring_direction)
        # holder.position is the expected tool centre with the ring up; the peg sits one
        # ring-offset above it. Seat the ring 12 mm out from the peg centre (42 mm clear of
        # the wall face on the 75 mm peg) so the fingertip pads never graze the wall panel.
        peg_point = np.array(holder.position) + np.array([0.0, 0.012, ring_offset])
        center = peg_point - ring_direction * ring_offset
        target = center - rotation @ offset
        hover = target + np.array([0.0, 0.10, 0.0])
        # Reorient well away from the wall first: a direct joint-space sweep to the hover
        # pose passed the hand through a neighbouring peg (wrench_m9, seed 7).
        standoff = None
        for distance in (0.20, 0.14):  # 0.25 m was out of reach near arm 1's base
            candidate = target + np.array([0.0, distance, 0.0])
            try:
                self.solve_ik(candidate, None, arm.spec.id, rotation=rotation)
            except MotionError:
                continue
            standoff = candidate
            break
        self._set_phase(arm.spec.id, f"Transfer {spec.id}")
        if standoff is not None:
            yield from self.move_task(standoff, rotation=rotation, arm_id=arm.spec.id)
        # Near storage a fallback transit (tuck, turn) would swing the loaded hand through
        # hung wrenches (wrench_m9 struck, seed 7): from the hover on, fail honestly instead.
        yield from self.move_task(hover, rotation=rotation, arm_id=arm.spec.id, transit=False)
        if len(self.finger_contacts(spec.id)) != 2:
            raise MotionError(f"Grasp lost during transfer of {spec.id}.")
        self._set_phase(arm.spec.id, f"Place {spec.id}")
        # Align the ring in front of the peg tip before sliding it on: a ring that met the
        # tip off-centre levered the wrench round in the grip into the hand (m8, m10).
        ring_offset_world = None
        for _ in range(4):
            pre_insert = target + np.array([0.0, 0.045, 0.0])
            yield from self.move_task(
                pre_insert, rotation=rotation, arm_id=arm.spec.id, duration=1.0, transit=False
            )
            position, _ = self.tool_pose(spec.id)
            axis_world = self.data.body(spec.id).xmat.reshape(3, 3)[:, 0]
            ring_offset_world = peg_point - (position - axis_world * ring_offset)
            ring_offset_world[1] = 0.0
            if float(np.linalg.norm(ring_offset_world)) < 0.001:
                break
            target = target + ring_offset_world
        # Seat the ring by measuring it against the peg and correcting before release;
        # the servo end-slack (~8 mm) exceeds the ring-to-peg clearance (1.5 mm on the
        # 3 mm peg for the smallest ring), so alignment must land within 1 mm.
        for _ in range(4):
            yield from self.move_task(
                target, rotation=rotation, arm_id=arm.spec.id, duration=1.6, transit=False
            )
            position, _ = self.tool_pose(spec.id)
            axis_world = self.data.body(spec.id).xmat.reshape(3, 3)[:, 0]
            ring_center = position - axis_world * ring_offset
            # The ring may rest anywhere along the peg, so only x and z are corrected:
            # nudging along y drove the fingertips into the wall when the tool pivoted.
            error = peg_point - ring_center
            # Along the peg only require the ring to be on it, between the wall face and
            # the tip: pushing it deeper drove fingertips into the wall, while ignoring y
            # let a ring in front of the tip pass and the tool fell on release.
            if holder.position[1] - 0.020 <= ring_center[1] <= holder.position[1] + 0.030:
                error[1] = 0.0
            if float(np.linalg.norm(error)) < 0.001:
                break
            target = target + error
        else:
            missed = float(np.linalg.norm(error)) * 1000
            raise MotionError(f"Ring never aligned with peg {holder.id}: off by {missed:.1f} mm.")
        self.data.ctrl[arm.grip_ctrl] = 255
        yield from self._settle_task(0.45)
        arm.held_tool = None
        self._set_phase(arm.spec.id, f"Verify {spec.id}")
        # Lift before withdrawing so the opening fingers cannot drag the ring outward
        # along the peg (observed 22 mm of drag without this).
        yield from self.move_task(
            target + np.array([0.0, 0.04, 0.09]),
            rotation=rotation,
            arm_id=arm.spec.id,
            duration=1.0,
            transit=False,
        )
        yield from self.move_task(
            hover + np.array([0.0, 0.0, 0.09]),
            rotation=rotation,
            arm_id=arm.spec.id,
            duration=0.8,
            transit=False,
        )
        # Back out to the stand-off before the wrist turns down again: turning at the
        # hover swept the hand into the next peg's tip (wall_m12, seed 0). The raised
        # stand-off has no IK solution at the low pegs beside arm 1's base (wall_m8).
        if standoff is not None:
            for retreat in (standoff + np.array([0.0, 0.0, 0.09]), standoff):
                try:
                    self.solve_ik(retreat, None, arm.spec.id, rotation=rotation)
                except MotionError:
                    continue
                yield from self.move_task(
                    retreat, rotation=rotation, arm_id=arm.spec.id, duration=0.9, transit=False
                )
                break
        # Verify once the arm has backed away and the wrench has stopped swinging.
        yield from self._settle_task(0.3)
        yield from self._await_verified_task(spec.id, seconds=3.0, hold=6)
        if not self.verify_tool_location(spec.id):
            raise MotionError(
                f"Released wrench did not hang on {holder.id}: {self.tool_pose(spec.id)}"
            )
        arm.contact_tool = None
        self._clear_phase(arm.spec.id)

    # ---------------------------------------------------------- deploy/stow

    def park_task(
        self, tool_id: str, rest: np.ndarray | None = None, place_yaw: float = 0.0
    ) -> Task:
        """Set a held tool down on the reserved strip (or a given spot and heading)."""
        arm = next((a for a in self.arms.values() if a.held_tool == tool_id), None)
        if arm is None:
            raise MotionError(f"No gripper is holding {tool_id}.")
        rest = self._free_park_slot(arm.spec.id) if rest is None else np.asarray(rest)
        position, _ = self.tool_pose(tool_id)
        tcp_rot = self.data.site_xmat[arm.site_id].reshape(3, 3)
        offset = tcp_rot.T @ (position - self.data.site_xpos[arm.site_id])
        target = rest - down_rotation(place_yaw) @ offset
        self._set_phase(arm.spec.id, f"Park {tool_id}")
        yield from self.move_task([target[0], target[1], 0.24], place_yaw, arm_id=arm.spec.id)
        yield from self.move_task(target, place_yaw, arm_id=arm.spec.id, duration=1.4)
        self.data.ctrl[arm.grip_ctrl] = 255
        yield from self._settle_task(0.45)
        arm.held_tool = None
        yield from self.move_task(
            [target[0], target[1], 0.24], place_yaw, arm_id=arm.spec.id, duration=1.0
        )
        yield from self._settle_task(0.3)
        parked, _ = self.tool_pose(tool_id)
        if np.linalg.norm(parked[:2] - rest[:2]) > 0.02 or not self._supported_by(
            tool_id, "workbench"
        ):
            raise MotionError(f"Parking verification failed for {tool_id}: {parked}")
        arm.contact_tool = None
        self._clear_phase(arm.spec.id)

    def park(self, tool_id: str) -> None:
        self.run_task(self.park_task(tool_id))

    def _free_park_slot(self, arm_id: str) -> np.ndarray:
        profile = self.manifest.clutter or self.manifest.scatter
        strips = dict(profile.parking)
        x0, x1, y0, y1 = strips.get(arm_id, strips.get("arm1", (0.10, 0.52, -0.48, -0.22)))
        occupied = [
            self.tool_pose(tool.id)[0][:2]
            for tool in self.manifest.tools
            if self.tool_pose(tool.id)[0][2] < 0.05
        ]
        columns = max(1, int((x1 - x0) / 0.21))
        rows = max(1, int((y1 - y0) / 0.115))
        for column in range(columns):
            for row in range(rows):
                x = x0 + 0.105 + column * 0.21
                y = y0 + 0.06 + row * 0.115
                spot = np.array([x, y])
                if all(np.linalg.norm(spot - other) > 0.09 for other in occupied):
                    return np.array([x, y, 0.006])
        raise MotionError("The parking strip is full; clutter exceeds the declared profile.")

    def deploy_task(self, arm_id: str) -> Task:
        yield from self._swing_task(arm_id, 0.0, ARM_STOWED, "deploy")

    def deploy_arm(self, arm_id: str) -> None:
        self.run_task(self.deploy_task(arm_id))

    def stow_task(self, arm_id: str) -> Task:
        arm = self.arms[arm_id]
        if arm.held_tool is not None:
            raise MotionError(f"{arm_id} still holds {arm.held_tool}; place it before stowing.")
        arm.state = ARM_STOWING
        self._set_phase(arm_id, f"Stow {arm_id}")
        yield from self._servo_task(arm, HOME, 2.0)
        yield from self._swing_task(arm_id, STOWED_ANGLE, ARM_STOWING, "stow", reverse=True)

    def stow_arm(self, arm_id: str) -> None:
        self.run_task(self.stow_task(arm_id))

    def _swing_task(
        self,
        arm_id: str,
        target_angle: float,
        from_state: str,
        label: str,
        *,
        reverse: bool = False,
    ) -> Task:
        arm = self.arms[arm_id]
        if not arm.spec.deployable or self._hinge_qpos is None:
            raise MotionError(f"{arm_id} is not a deployable arm.")
        if arm.state != from_state:
            raise MotionError(f"{arm_id} is {arm.state}, not {from_state}.")
        arm.state = ARM_DEPLOYING if not reverse else ARM_STOWING
        start_angle = float(self.data.qpos[self._hinge_qpos])
        # Swept collision check of the swing on scratch data with the arm at HOME.
        self.scratch.qpos[:] = self.data.qpos
        self.scratch.qvel[:] = 0
        count = max(24, math.ceil(abs(target_angle - start_angle) / 0.02))
        for blend in np.linspace(0, 1, count + 1):
            angle = start_angle + (target_angle - start_angle) * blend
            self.scratch.qpos[self._hinge_qpos] = angle
            mujoco.mj_forward(self.model, self.scratch)
            self.assert_safe_contacts(self.scratch)
        self.checked_segments += 1
        self._set_phase(arm_id, f"{'Stow' if reverse else 'Deploy'} {arm_id}")
        steps = math.ceil(4.0 / self.model.opt.timestep)
        segment = self._begin_segment(arm_id, steps, [start_angle], [target_angle], kind="hinge")
        yield from self._drive_segment_task(segment, steps)
        self._end_segment(segment)
        yield from self._settle_task(0.4)
        angle_error = abs(float(self.data.qpos[self._hinge_qpos]) - target_angle)
        speed = abs(
            float(self.data.qvel[self.model.jnt_dofadr[self.model.joint("deploy_hinge").id]])
        )
        if angle_error > 0.02 or speed > 0.05:
            raise MotionError(
                f"{label} did not verify: angle error {angle_error:.3f}, speed {speed:.3f}."
            )
        arm.state = ARM_WORKING if not reverse else ARM_STOWED
        self.checked_segments += 1
        self._clear_phase(arm_id)

    # ------------------------------------------------- internal scene helpers

    def park_pose(self, tool_id: str, slot: int) -> np.ndarray:
        """Deterministic parking-strip pose for clutter sifting (US4)."""
        profile = self.manifest.profile("clutter" if self.manifest.clutter else "clear")
        x0, x1, y0, y1 = profile.parking or (0.86, 1.00, -0.40, 0.40)
        tool = self.manifest.tool(tool_id)
        y = y0 + (slot % max(1, int((y1 - y0) / 0.11))) * 0.11 + 0.06
        x = x0 + (slot // max(1, int((y1 - y0) / 0.11))) * 0.07
        z = tool.length / 2 + 0.001 if tool.kind.value.startswith("socket") else 0.006
        return np.array([x, min(y, y1 - 0.05), z])
