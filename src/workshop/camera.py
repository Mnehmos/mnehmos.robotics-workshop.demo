"""Programmatic camera direction: follow the action in recordings and the live viewer.

The director only reads the simulation. Each frame it finds where each arm is working (its
gripper, or the holder or pad spot it is placing at) and picks a shot:

- wide: the scene's establishing view, at the start, the end, and while nothing happens;
- two_shot: both arms working apart, framed together;
- follow: one arm, or both arms working close together;
- close: a key moment (handoff, placement, regrasp, grasp) on one arm.

Shots hold for a minimum on-screen time; a higher-priority moment may cut in after a shorter
hold. Timing is in video seconds, so the edit is paced for what the viewer sees.

Camera movement is kept calm, like an operator on a tripod rather than a camera chasing the
gripper. A demo that re-aimed at the gripper every frame, recomputed the viewing angle as the
arm reached, and swept across the bench on every shot change read as jarring at 10x. So:

- a held shot keeps its framing while the action stays inside a comfort zone, and reframes
  only when the action leaves it;
- every shot change and reframe is one eased move (it starts and stops at rest, lasts
  1.2-3.2 s by distance, and pulls back a little on long moves); cuts read as teleports;
- nothing drifts while a shot holds.

At fast-forward (recordings run at 10x) a grasp lasts a fifth of a second on screen and each
arm changes action about twice a second, so the director holds shots twice as long, keeps
close-ups for handoffs, regrasps, and placements, and frames follow and close shots wider.
"""

import math
from dataclasses import dataclass, replace

import numpy as np

from workshop.display import make_camera

MOMENT_PRIORITY = {
    "Recovery": 7,
    "Safety": 6,
    "Hand off": 4,
    "Regrasp": 3,
    "Place": 3,
    "Grasp": 2,
    "Verify": 1,
}
MIN_SHOT_SECONDS = {"wide": 2.5, "two_shot": 3.0, "follow": 2.5, "close": 2.0}
PREEMPT_SECONDS = 1.0  # a more important moment may cut in after this much of a shot
IDLE_SECONDS = 1.5  # nothing happening for this long returns to the wide shot
FAST_SPEED = 4.0  # playback speed from which the fast-forward edit applies
EYE_HINT = (0.75, 1.2)  # open front of the bench; the camera always views from this side
BENCH_CENTRE = (0.72, 0.0)

# Calm camera movement (video seconds, metres, degrees).
COMFORT_ZONE = 0.18  # a held shot reframes once the action moves this share of its distance
AZIMUTH_RELOCK = 30.0  # a reframe turns only if the ideal view differs by more than this
DISTANCE_RELOCK = 0.20  # a reframe zooms only if the ideal distance differs by this share


@dataclass(frozen=True)
class Focus:
    """Where one arm's current action is happening."""

    arm_id: str
    verb: str
    subject: str
    point: tuple[float, float, float]
    base: tuple[float, float] | None = None  # the acting arm's base, for side-on views


@dataclass(frozen=True)
class Shot:
    kind: str  # "wide" | "two_shot" | "follow" | "close"
    subject: str  # arm id, "both", or "" for the wide shot
    lookat: tuple[float, float, float]
    distance: float
    azimuth: float
    elevation: float
    priority: int = 0


def parse_phase(text: str) -> tuple[str, str]:
    """Split an arm action such as "Hand off wrench_m9" into (verb, subject)."""
    if text.startswith("Hand off "):
        return "Hand off", text[len("Hand off ") :]
    verb, _, subject = text.partition(" ")
    return verb, subject


def facing_azimuth(point) -> float:
    """Azimuth in degrees that views a point from the open front of the bench."""
    dx = float(point[0]) - EYE_HINT[0]
    dy = float(point[1]) - EYE_HINT[1]
    return math.degrees(math.atan2(dy, dx)) % 360.0


def side_azimuth(point, base) -> float:
    """View an arm's action side-on, from the half of the bench facing its centre.

    Viewed from the bench front, an arm reaching for the wall hid the peg behind its own
    shoulder and elbow (wrench_m10 close-up). Looking across the base-to-target line keeps
    both the arm and what it is doing in view.
    """
    reach = np.array(point[:2], dtype=float) - np.array(base[:2], dtype=float)
    if float(np.linalg.norm(reach)) < 0.1:
        return facing_azimuth(point)
    sides = (np.array([-reach[1], reach[0]]), np.array([reach[1], -reach[0]]))
    toward_centre = np.array(BENCH_CENTRE) - np.array(point[:2], dtype=float)
    eye = max(sides, key=lambda side: float(side @ toward_centre))
    return math.degrees(math.atan2(-eye[1], -eye[0])) % 360.0


def view_azimuth(focus: Focus) -> float:
    if focus.base is None:
        return facing_azimuth(focus.point)
    return side_azimuth(focus.point, focus.base)


def shot_for(
    foci: list[Focus],
    wide: Shot,
    *,
    close_priority: int = 2,
    close_distance: float = 0.8,
    follow_distance: float = 1.35,
) -> Shot:
    """The shot the current action calls for, ignoring timing."""
    if not foci:
        return wide
    best = max(foci, key=lambda focus: (MOMENT_PRIORITY.get(focus.verb, 0), focus.arm_id))
    priority = MOMENT_PRIORITY.get(best.verb, 0)
    if priority >= close_priority:
        return Shot(
            "close", best.arm_id, best.point, close_distance, view_azimuth(best), -28.0, priority
        )
    if len(foci) >= 2:
        first, second = (np.array(focus.point) for focus in foci[:2])
        separation = float(np.linalg.norm(first[:2] - second[:2]))
        middle = tuple(float(v) for v in (first + second) / 2)
        if separation > 0.45:
            distance = float(np.clip(1.0 + 1.4 * separation, 1.6, 3.0))
            return Shot("two_shot", "both", middle, distance, facing_azimuth(middle), -32.0, 1)
        return Shot(
            "follow", "both", middle, follow_distance + 0.05, facing_azimuth(middle), -30.0, 1
        )
    return Shot("follow", best.arm_id, best.point, follow_distance, view_azimuth(best), -30.0, 1)


def _turn(from_degrees: float, to_degrees: float) -> float:
    """Signed shortest rotation between two azimuths, in degrees."""
    return (to_degrees - from_degrees + 180.0) % 360.0 - 180.0


TRANSITION_MIN_SECONDS = 1.2  # an eased move lasts this long for a small reframe
TRANSITION_MAX_SECONDS = 3.2  # and this long for a move across the bench
TRANSITION_PULLBACK = 0.35  # extra distance per metre of aim travel, at the middle of a move


def _ease(progress: float) -> float:
    """Smootherstep: the camera starts and stops with zero speed and zero acceleration."""
    u = min(1.0, max(0.0, progress))
    return u * u * u * (u * (6.0 * u - 15.0) + 10.0)


@dataclass
class _Move:
    start: tuple
    end: tuple
    began: float
    seconds: float
    pullback: float


class CameraDirector:
    """Moves a free MuJoCo camera to follow the action; never touches physics."""

    def __init__(self, adapter, speed: float = 1.0):
        self.adapter = adapter
        fast = float(speed) >= FAST_SPEED
        self.hold_scale = 2.0 if fast else 1.0
        self.close_priority = 3 if fast else 2  # at fast-forward a grasp is a blink
        self.close_distance = 1.45 if fast else 0.8  # wider, so a fast arm stays in frame
        self.follow_distance = 1.8 if fast else 1.35
        preset = make_camera(0, adapter.manifest.id)
        self.wide = Shot(
            "wide",
            "",
            tuple(float(v) for v in preset.lookat),
            float(preset.distance),
            float(preset.azimuth),
            float(preset.elevation),
        )
        self.reset()

    def reset(self) -> None:
        self.time = 0.0
        self.shot = self.wide
        self.started = 0.0
        self.last_active = -math.inf
        self.reframes = 0
        self._frame = None  # (lookat, distance, azimuth, elevation) the camera is aiming for
        self._pose = None  # (lookat, distance, azimuth, elevation) currently shown
        self._move = None  # the eased move under way, if any

    def foci(self) -> list[Focus]:
        adapter = self.adapter
        manifest = adapter.manifest
        tool_ids = {tool.id for tool in manifest.tools}
        result = []
        safety = getattr(adapter, "awareness", None)
        if safety:
            for arm_id, state in safety.states.items():
                if state in {"slowing", "yielding", "halted", "recovering"}:
                    point = adapter.tcp(arm_id)
                    incident = safety.incidents[-1] if safety.incidents else None
                    if state == "recovering" and incident and incident.position:
                        point = np.array(incident.position)
                    result.append(
                        Focus(
                            arm_id,
                            "Recovery" if state == "recovering" else "Safety",
                            state,
                            tuple(float(v) for v in point),
                        )
                    )
        reacting = {focus.arm_id for focus in result}
        for arm_id, text in list(adapter.arm_phases.items()):
            arm = adapter.arms.get(arm_id)
            if arm is None or not text or arm_id in reacting:
                continue
            verb, subject = parse_phase(text)
            gripper = np.array(adapter.data.site_xpos[arm.site_id], dtype=float)
            point = gripper
            if verb in ("Place", "Verify") and subject in tool_ids:
                point = np.array(manifest.holder_for(subject).position, dtype=float)
            elif verb == "Transfer" and subject in tool_ids:
                point = (gripper + np.array(manifest.holder_for(subject).position)) / 2
            elif verb == "Hand off" and manifest.pad is not None:
                spot = min(
                    manifest.pad.spots,
                    key=lambda s: float(np.linalg.norm(np.array(s.position[:2]) - gripper[:2])),
                )
                point = np.array(spot.position, dtype=float)
            elif verb in ("Deploy", "Stow"):
                point = np.array(arm.spec.base, dtype=float) + np.array([0.0, 0.0, 0.35])
            point = np.array([point[0], point[1], float(np.clip(point[2], 0.0, 0.45))])
            base = (float(arm.spec.base[0]), float(arm.spec.base[1]))
            result.append(Focus(arm_id, verb, subject, tuple(float(v) for v in point), base))
        return result

    def update(self, camera, dt: float) -> None:
        """Advance the edit by dt video seconds and move the camera."""
        dt = max(0.0, float(dt))
        self.time += dt
        foci = self.foci()
        if foci:
            self.last_active = self.time
        if self.shot.kind in ("close", "follow") and self.shot.subject != "both":
            live = next((focus for focus in foci if focus.arm_id == self.shot.subject), None)
            if live is not None:
                # Keep the shot's idea of where its arm is, and rate a close-up by what the arm
                # is doing now: a close-up held on arm 2 approaching a tool kept arm 1 hanging a
                # wrench out of view, because it kept the priority of the moment it started on.
                # A follow keeps its base priority so a key moment on its arm still cuts to a
                # close-up. Where the camera actually aims is decided by _frame_shot.
                self.shot = replace(
                    self.shot,
                    lookat=live.point,
                    azimuth=view_azimuth(live),
                    priority=(
                        MOMENT_PRIORITY.get(live.verb, 0)
                        if self.shot.kind == "close"
                        else self.shot.priority
                    ),
                )
        desired = None
        if foci or self.time - self.last_active >= IDLE_SECONDS * self.hold_scale:
            desired = shot_for(
                foci,
                self.wide,
                close_priority=self.close_priority,
                close_distance=self.close_distance,
                follow_distance=self.follow_distance,
            )
        changed = False
        if desired is not None:
            held = self.time - self.started
            # The opening establishing shot always plays in full; later shots may be cut into.
            opening = self.shot.kind == "wide" and self.started == 0.0
            if (desired.kind, desired.subject) == (self.shot.kind, self.shot.subject):
                self.shot = desired  # same shot: keep its subject's latest position
            elif held >= MIN_SHOT_SECONDS[self.shot.kind] * self.hold_scale or (
                not opening
                and desired.priority > self.shot.priority
                and held >= PREEMPT_SECONDS * self.hold_scale
            ):
                self.shot, self.started = desired, self.time
                changed = True
        self._frame_shot(changed)
        self._glide(camera, dt)

    def _frame_shot(self, changed: bool) -> None:
        """Decide where the camera aims: hold still, or start one smooth move to a new framing.

        A cut to a distant framing read as the camera teleporting between shots, so every shot
        change and every reframe is a single eased move instead.
        """
        shot = self.shot
        ideal = (
            np.array(shot.lookat, dtype=float),
            float(shot.distance),
            shot.azimuth % 360.0,
            float(shot.elevation),
        )
        if self._frame is None:
            self._frame = self._pose = ideal
            return
        if changed:
            self._aim(ideal)
            return
        if self._move is not None:
            return  # finish the move under way before reframing again
        lookat, distance, azimuth, elevation = self._frame
        reframe = False
        if float(np.linalg.norm(ideal[0] - lookat)) > COMFORT_ZONE * distance:
            lookat = ideal[0]  # the action left the comfort zone: reframe on it
            if abs(_turn(azimuth, ideal[2])) > AZIMUTH_RELOCK:
                azimuth = ideal[2]
            reframe = True
        if abs(ideal[1] - distance) > DISTANCE_RELOCK * distance:
            distance = ideal[1]
            reframe = True
        if reframe:
            self.reframes += 1
            self._aim((lookat, distance, azimuth, ideal[3]))

    def _aim(self, frame) -> None:
        """Start an eased move from the current pose; longer moves take longer and pull back."""
        self._frame = frame
        start = self._pose
        travel = float(np.linalg.norm(frame[0] - start[0]))
        size = max(travel, abs(_turn(start[2], frame[2])) / 90.0, abs(frame[1] - start[1]) / 2.0)
        seconds = TRANSITION_MIN_SECONDS + (TRANSITION_MAX_SECONDS - TRANSITION_MIN_SECONDS) * min(
            1.0, size
        )
        self._move = _Move(start, frame, self.time, seconds, TRANSITION_PULLBACK * travel)

    def _glide(self, camera, dt: float) -> None:
        move = self._move
        if move is not None:
            progress = (self.time - move.began) / move.seconds
            eased = _ease(progress)
            (look0, dist0, az0, el0), (look1, dist1, az1, el1) = move.start, move.end
            arc = move.pullback * math.sin(math.pi * min(1.0, max(0.0, progress)))
            self._pose = (
                look0 + (look1 - look0) * eased,
                dist0 + (dist1 - dist0) * eased + arc,
                (az0 + _turn(az0, az1) * eased) % 360.0,
                el0 + (el1 - el0) * eased,
            )
            if progress >= 1.0:
                self._pose, self._move = move.end, None
        lookat, distance, azimuth, elevation = self._pose
        camera.lookat[:] = lookat
        camera.distance = float(distance)
        camera.azimuth = float(azimuth)
        camera.elevation = float(elevation)
