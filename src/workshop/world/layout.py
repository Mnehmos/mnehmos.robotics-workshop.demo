"""Seeded rejection sampling of clear, bounded pickup poses."""

import math
from dataclasses import dataclass

import numpy as np

from .catalog import SCENE_001_HOLDERS, THICKNESS, grip_shift
from .models import ScatterProfile, SceneManifest, Slot, ToolSpec

SIZES = (8, 10, 12, 13, 14, 17)
RACK_TOP = 0.012
RACK_X = 0.65
SLOTS = {
    holder.id: Slot(holder.id, holder.tool_id, holder.position, holder.yaw)
    for holder in SCENE_001_HOLDERS
}


def tool_length(size: int) -> float:
    return 0.13 + size * 0.0035


@dataclass(frozen=True)
class Spawn:
    size: int
    x: float
    y: float
    yaw: float

    @property
    def position(self) -> tuple[float, float, float]:
        return self.x, self.y, THICKNESS / 2 + 0.001


def corners(pose: Spawn, clearance: float = 0.006) -> np.ndarray:
    # The wider footprint also reserves space for the open gripper around the handle.
    half_length = tool_length(pose.size) / 2 + clearance
    half_width = 0.050 + clearance
    rectangle = np.array(
        [
            [-half_length, -half_width],
            [half_length, -half_width],
            [half_length, half_width],
            [-half_length, half_width],
        ]
    )
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return rectangle @ np.array([[c, s], [-s, c]]) + [pose.x, pose.y]


def overlaps(a: np.ndarray, b: np.ndarray) -> bool:
    """Separating-axis test for two convex rectangles."""
    for polygon in (a, b):
        for i in (0, 1):
            edge = polygon[i + 1] - polygon[i]
            axis = np.array([-edge[1], edge[0]])
            pa, pb = a @ axis, b @ axis
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def random_layout(seed: int) -> tuple[Spawn, ...]:
    if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed < 2**32:
        raise ValueError("Seed must be an integer from 0 to 4294967295.")
    rng = np.random.default_rng(seed)
    for _ in range(150):
        placed: list[Spawn] = []
        polygons: list[np.ndarray] = []
        for size in rng.permutation(SIZES):
            for _ in range(800):
                pose = Spawn(
                    int(size),
                    float(rng.uniform(0.20, 0.48)),
                    float(rng.uniform(-0.36, 0.36)),
                    float(rng.uniform(-1.3, 1.3)),
                )
                polygon = corners(pose)
                if (
                    polygon[:, 0].min() < 0.12
                    or polygon[:, 0].max() > 0.53
                    or abs(polygon[:, 1]).max() > 0.42
                    or np.hypot(pose.x, pose.y) < 0.31
                ):
                    continue
                if any(overlaps(polygon, other) for other in polygons):
                    continue
                placed.append(pose)
                polygons.append(polygon)
                break
            else:
                break
        if len(placed) == len(SIZES):
            return tuple(sorted(placed, key=lambda p: p.size))
    raise ValueError(f"Could not find a clear layout for seed {seed}.")


# ---------------------------------------------------------------------------
# Manifest-driven scatter (scene 002 and later scenes)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ScatterPose:
    tool_id: str
    x: float
    y: float
    z: float
    yaw: float
    handoff: bool = False  # spawned in the non-storing arm's region


def footprint(
    tool: ToolSpec, x: float, y: float, yaw: float, clearance: float = 0.006
) -> np.ndarray:
    """Axis-reserved spawn rectangle (wrench) or square (socket), gripper clearance included.

    Sockets reserve the open-gripper envelope (0.040 half) rather than their small radius:
    a socket parked beside a wrench must not put that wrench inside the descending open
    fingers (observed contact-guard failure, kept as a regression scenario).
    """
    if tool.kind.value.startswith("socket"):
        half = 0.040 + clearance
        rectangle = np.array([[-half, -half], [half, -half], [half, half], [-half, half]])
        yaw = 0.0
    else:
        half_length = tool.length / 2 + clearance
        # Thin long tools (levels, pry bars) keep a tighter cross-axis envelope: still
        # past the open-finger span (0.044) with the neighbour-inflation margin.
        cross = 0.044 if tool.kind.value in ("level", "pry_bar") else 0.050
        half_width = cross + clearance
        rectangle = np.array(
            [
                [-half_length, -half_width],
                [half_length, -half_width],
                [half_length, half_width],
                [-half_length, half_width],
            ]
        )
    c, s = math.cos(yaw), math.sin(yaw)
    return rectangle @ np.array([[c, s], [-s, c]]) + [x, y]


BODY_HALF_WIDTH = 0.018  # widest wrench head (3/4 in jaws), level caps, pry-bar heel
FINGER_HALF_SPAN = 0.050  # open fingers across the grip, beyond the body
FINGER_HALF_LENGTH = 0.022  # finger pads along the tool axis around the grip point


def spawn_shapes(
    tool: ToolSpec, x: float, y: float, yaw: float, shift: float = 0.0, clearance: float = 0.006
) -> list[np.ndarray]:
    """Space a scattered tool really needs: its body, plus the open fingers at the grip.

    The full-length gripper-width rectangle of ``footprint`` reserved ~60% empty bench and
    jammed the 37-tool scatter once the handoff pad took its share. Fingers only close at
    the grip point (shifted along the tool for wall-peg tools); the palm stays above
    neighbouring tools. Sockets keep their full open-gripper square.
    """
    if tool.kind.value.startswith("socket"):
        return [footprint(tool, x, y, yaw, clearance)]
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, s], [-s, c]])

    def rect(cx: float, half_x: float, half_y: float) -> np.ndarray:
        corners = np.array(
            [[-half_x, -half_y], [half_x, -half_y], [half_x, half_y], [-half_x, half_y]]
        )
        return (corners + [cx, 0.0]) @ rotation + [x, y]

    return [
        rect(0.0, tool.length / 2 + clearance, BODY_HALF_WIDTH + clearance),
        rect(shift, FINGER_HALF_LENGTH + clearance, FINGER_HALF_SPAN + clearance),
    ]


def _rect_polygon(rect: tuple[float, float, float, float]) -> np.ndarray:
    x0, x1, y0, y1 = rect
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])


def _in_zone(
    polygon: np.ndarray, zone, base: tuple[float, float, float], x: float, y: float
) -> bool:
    zx0, zx1 = zone.x
    zy0, zy1 = zone.y
    if polygon[:, 0].min() < zx0 or polygon[:, 0].max() > zx1:
        return False
    if polygon[:, 1].min() < zy0 or polygon[:, 1].max() > zy1:
        return False
    reach = math.hypot(x - base[0], y - base[1])
    if reach < zone.inner or reach > zone.outer:
        return False
    return not any(overlaps(polygon, _rect_polygon(rect)) for rect in zone.forbidden)


def sample_scatter(
    manifest: SceneManifest, profile: ScatterProfile, seed: int
) -> tuple[ScatterPose, ...]:
    """Seeded non-overlapping scatter across the profile's zones (clear profile)."""
    if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed < 2**32:
        raise ValueError("Seed must be an integer from 0 to 4294967295.")
    rng = np.random.default_rng(seed)
    bases = {arm.id: arm.base for arm in manifest.arms}
    owners = {tool.id: manifest.holder_for(tool.id).arm_id for tool in manifest.tools}
    arm_ids = [arm.id for arm in manifest.arms]
    handoff: set[str] = set()
    if profile.handoff_count and len(arm_ids) == 2:
        # Seeded choice of tools that must travel through the handoff pad: an even share
        # of each arm's wrenches and sockets (long tools are too long for the far regions).
        for arm_id in arm_ids:
            pool = sorted(
                tool.id
                for tool in manifest.tools
                if owners[tool.id] == arm_id and tool.kind.value not in ("level", "pry_bar")
            )
            count = min(profile.handoff_count // 2, len(pool))
            chosen = rng.choice(len(pool), size=count, replace=False)
            handoff.update(pool[int(index)] for index in chosen)

    # Reserve the least flexible spaces before small tools fragment the free area.
    # Use the same physical/gripper footprint as collision rejection, with stable ties.
    def reserved_area(tool: ToolSpec) -> float:
        return float(
            sum(
                np.linalg.norm(shape[1] - shape[0]) * np.linalg.norm(shape[2] - shape[1])
                for shape in spawn_shapes(tool, 0.0, 0.0, 0.0)
            )
        )

    packing_order = sorted(manifest.tools, key=reserved_area, reverse=True)
    for _ in range(250):
        placed: list[ScatterPose] = []
        polygons: list[np.ndarray] = []
        for tool in packing_order:
            if tool.id in handoff:
                other = next(arm_id for arm_id in arm_ids if arm_id != owners[tool.id])
                zones = [
                    zone
                    for zone in (profile.handoff_zones or profile.zones)
                    if zone.arm_id == other and tool.kind.value in zone.kinds
                ]
            else:
                zones = [zone for zone in profile.zones if tool.kind.value in zone.kinds]
            for zone in zones:
                for _ in range(800):
                    x = float(rng.uniform(*zone.x))
                    y = float(rng.uniform(*zone.y))
                    yaw = (
                        0.0
                        if tool.kind.value.startswith("socket")
                        else float(rng.uniform(-1.3, 1.3))
                    )
                    shift = grip_shift(tool, manifest.holder_for(tool.id))
                    shapes = spawn_shapes(tool, x, y, yaw, shift)
                    if not all(_in_zone(shape, zone, bases[zone.arm_id], x, y) for shape in shapes):
                        continue
                    if any(overlaps(shape, other) for shape in shapes for other in polygons):
                        continue
                    z = (
                        tool.length / 2 + 0.001
                        if tool.kind.value.startswith("socket")
                        else THICKNESS / 2 + 0.001
                    )
                    placed.append(ScatterPose(tool.id, x, y, z, yaw, tool.id in handoff))
                    polygons.extend(shapes)
                    break
                else:
                    continue
                break
            else:
                break
        if len(placed) == len(manifest.tools):
            by_id = {pose.tool_id: pose for pose in placed}
            return tuple(by_id[tool.id] for tool in manifest.tools)
    raise ValueError(f"Could not find a clear layout for seed {seed} in scene {manifest.id}.")
