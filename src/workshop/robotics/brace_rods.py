"""Wall bracing rods as real pieces of steel for the robot to pick up, hang, and tighten.

Each rod is one free body: a 3/4 in bar with a ball at each end, two lifting tees for the crane's
clamps, two square spools for the robot's hooks, and a worm-geared take-up. Turning the take-up's
hexagon head with a bolt driver shortens the rod. A rod body has its Y axis along the rod and its
X axis away from the robot. The rods wait beside the roof beams, and the crane lays them on the
beam stands one at a time.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from .erection import (
    BAY,
    DENSITY,
    IN,
    LUG_HALF,
    LUG_Y,
    ROD_FLAT,
    ROD_RADIUS,
    ROD_THETA,
    Part,
    build_erection,
    build_rods,
)

ROBOT_RODS = ("rod_wall_l0", "rod_wall_l1")  # in the order they go in, farthest first
HEAD_RADIUS = 0.95 * IN  # a ball, so it beds into its pocket at any slope
HEAD_SINK = 0.017  # m from a ball's middle back to where the pocket's edges stop it
# Slack behind each bracket when a rod is centred between them, so its balls clear the pockets on
# the way down.
UPPER_PLAY, LOWER_PLAY = 0.019, 0.019  # m
SPOOL_AT = 1.00  # m from the rod's middle to each pick-up spool
SPOOL_CORE, SPOOL_RIM = 0.017, 0.030  # half widths
SPOOL_HALF = 0.024  # half the gap between the rims; the hook is 32 mm wide
TAKE_UP_AT = 2.45  # m from the rod's middle, on its upper half
TAKE_UP_HALF = (0.030, 0.050, 0.034)
NECK = 0.012  # m between the take-up and its hexagon head; a socket may lean as the rod shifts
LEAD = 0.002  # m of rod drawn in per turn of the hexagon head
WORM_DRAG = 3.0  # Nm to turn the take-up with no load
WORM_EFFICIENCY = 0.30  # self-locking, so the rod stays tight when the driver leaves
REST_AT = 2.10  # m from the middle to the square blocks a rod rests on, so it cannot roll
TEE_AT, TEE_LENGTH, TEE_TOP = 0.60, 0.15, 0.135  # m; as far apart as the crane's clamps
KEEL_AT, KEEL_HALF, KEEL_DROP = 1.55, (0.012, 0.12, 0.035), 0.110  # m; steel, below the rod
TEE_WIDTH = 3.94 * IN  # like a roof beam's flange

STEEL = {"contype": 1, "conaffinity": 3, "solref": [0.005, 1.0], "friction": [0.4, 0.005, 0.0001]}


def lean(rod: str) -> float:
    """Installed turn about X: rod 0 of a pair climbs toward frame B, rod 1 falls."""
    return -ROD_THETA if rod.endswith("1") else ROD_THETA


def head_face(play: float) -> float:
    """Distance from the middle of a rod to the inner face of a head."""
    span = (BAY - 2 * LUG_Y * IN) / math.cos(ROD_THETA)
    return span / 2 + LUG_HALF * IN / math.cos(ROD_THETA) + play


def rod_parts() -> dict[str, Part]:
    """What the crane must know to lift the left wall's rods from beside the roof beams."""
    parts = {}
    for row, name in enumerate(ROBOT_RODS):
        store = np.array([-6.1, 16.6 + 0.45 * row, 0.35 + SPOOL_CORE])
        parts[name] = Part(
            name,
            [],
            (store, -math.pi / 2, 0.0),
            installed(name)[0],
            np.array([0, 0, TEE_TOP]),
            math.pi / 2,
            0.0,
            clamp=5000.0,
            width=TEE_WIDTH,
        )
    return parts


def add_rods(site: mujoco.MjSpec) -> None:
    """Lay the left wall's two rods beside the roof beams."""
    box, bar = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
    galv, dark, gold = [0.72, 0.76, 0.80, 1], [0.20, 0.22, 0.25, 1], [0.95, 0.78, 0.2, 1]
    for name, part in rod_parts().items():
        store = part.store[0]
        body = site.worldbody.add_body(name=name, pos=store)
        body.quat = [math.sqrt(0.5), 0, 0, -math.sqrt(0.5)]  # lying along X, like the beams
        body.add_freejoint(name=f"free_{name}")
        # Heads at the frame B end (+Y) and the frame A end.
        plays = {1: UPPER_PLAY, -1: LOWER_PLAY}
        climb = 1 if lean(name) > 0 else -1
        faces = {s: head_face(plays[s * climb]) for s in (-1, 1)}
        ends = {s: face + HEAD_SINK for s, face in faces.items()}
        body.add_geom(
            type=mujoco.mjtGeom.mjGEOM_CAPSULE,
            name=f"{name}_bar",
            fromto=[0, -ends[-1], 0, 0, ends[1], 0],
            size=[ROD_RADIUS, 0, 0],
            density=DENSITY,
            rgba=galv,
            **STEEL,
        )
        for s in (-1, 1):
            body.add_geom(
                type=box,
                pos=[0, s * (faces[s] - 0.030), 0],
                size=[ROD_FLAT, 0.030, ROD_FLAT],
                density=DENSITY,
                rgba=galv,
                **STEEL,
            )
            body.add_geom(
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                pos=[0, s * ends[s], 0],
                size=[HEAD_RADIUS, 0, 0],
                density=DENSITY,
                rgba=gold,
                **STEEL,
            )
            body.add_geom(
                type=box,
                pos=[0, s * REST_AT, 0],
                size=[SPOOL_CORE, 0.035, SPOOL_CORE],
                density=2700,
                rgba=dark,
                **STEEL,
            )
            # A weight under the rod keeps it from rolling over in the hooks and brackets.
            body.add_geom(
                type=box,
                pos=[0, s * KEEL_AT, -KEEL_DROP],
                size=list(KEEL_HALF),
                density=DENSITY,
                rgba=dark,
                **STEEL,
            )
            body.add_geom(
                type=box,
                pos=[0, s * KEEL_AT, -KEEL_DROP / 2],
                size=[0.005, 0.03, KEEL_DROP / 2],
                density=DENSITY,
                rgba=dark,
                **STEEL,
            )
            for half, z in (
                ([TEE_WIDTH / 2, TEE_LENGTH, 0.004], TEE_TOP - 0.004),
                ([0.003, TEE_LENGTH, (TEE_TOP - 0.008) / 2], (TEE_TOP - 0.008) / 2),
            ):
                body.add_geom(
                    type=box,
                    pos=[0, s * TEE_AT, z],
                    size=half,
                    density=2700,
                    rgba=dark,
                    **STEEL,
                )
            for part, y, half in (
                ("core", 0.0, [SPOOL_CORE, SPOOL_HALF, SPOOL_CORE]),
                ("rim", SPOOL_HALF + 0.003, [SPOOL_RIM, 0.003, SPOOL_RIM]),
                ("rim", -SPOOL_HALF - 0.003, [SPOOL_RIM, 0.003, SPOOL_RIM]),
            ):
                body.add_geom(
                    type=box,
                    pos=[0, s * SPOOL_AT + y, 0],
                    size=half,
                    density=2700,  # aluminium
                    rgba=dark if part == "core" else gold,
                    **STEEL,
                )
        at = math.copysign(TAKE_UP_AT, lean(name))
        body.add_geom(
            type=box, pos=[0, at, 0], size=list(TAKE_UP_HALF), density=5000, rgba=dark, **STEEL
        )
        worm = body.add_body(name=f"{name}_worm", pos=[-TAKE_UP_HALF[0] - NECK, at, 0])
        worm.quat = [math.sqrt(0.5), 0, -math.sqrt(0.5), 0]  # its Z axis points at the robot
        worm.add_joint(
            name=f"{name}_turn",
            type=mujoco.mjtJoint.mjJNT_HINGE,
            axis=[0, 0, 1],
            armature=0.002,
            frictionloss=WORM_DRAG,
            solref_friction=[0.004, 1.0],
            solimp_friction=[0.98, 0.999, 0.001, 0.5, 2],
        )
        worm.add_geom(
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname="hex_head",
            contype=8,
            conaffinity=8,
            friction=[0.2, 0.005, 0.0005],
            solref=[0.004, 1.0],
            mass=0.12,
            rgba=gold,
        )
        worm.add_geom(
            type=bar,
            fromto=[0, 0, -NECK, 0, 0, 0],
            size=[0.010, 0, 0],
            contype=0,
            conaffinity=0,
            mass=0.03,
            rgba=dark,
        )
        for s in (-1, 1):
            for half, z in (([0.08, 0.12, 0.05], 0.30), ([0.056, 0.096, 0.125], 0.125)):
                site.worldbody.add_geom(
                    site.find_default("timber"),
                    type=box,
                    pos=[store[0] + s * REST_AT, store[1], z],
                    size=half,
                )


def installed(rod: str) -> tuple[np.ndarray, np.ndarray]:
    """Where a rod's middle belongs with the bay as drawn, and its turn."""
    ends = {r.name: r for r in build_rods()}[rod]
    parts = build_erection()[1]
    a, b = (parts[p].goal + np.array(q) for p, q in zip(ends.parts, ends.points))
    c, s = math.cos(lean(rod)), math.sin(lean(rod))
    return (a + b) / 2, np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
