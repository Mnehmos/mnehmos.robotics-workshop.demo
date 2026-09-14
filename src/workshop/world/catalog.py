"""Per-scene tool catalogs and holder layouts: pure data, no physics.

Scene 001 reproduces the v0.1 ids and geometry exactly. Scene 002 declares the full
metric + SAE catalog across three storage kinds (wall pegs, bench slots, rail posts)
plus long tools (levels, pry bars) on their own peg row, and two arm zones.
`HolderSpec.position` is the expected tool-centre position when correctly stored,
matching the v0.1 slot convention.
"""

import math
from dataclasses import replace

from workshop.world.models import (
    SIZES,
    HandoffPad,
    HolderSpec,
    StagingSpot,
    StorageKind,
    ToolKind,
    ToolSpec,
)

THICKNESS = 0.010
RACK_TOP = 0.012
RACK_X = 0.65

# ---------------------------------------------------------------------------
# Shared geometry helpers (primitive tools; assumptions recorded in docs/decisions)
# ---------------------------------------------------------------------------


def wrench_length(size_mm: float) -> float:
    return 0.13 + size_mm * 0.0035


def socket_height(size_mm: float) -> float:
    return 0.024 + size_mm * 0.0005


def socket_radius(size_mm: float) -> float:
    return size_mm / 2000 + 0.0055


def tool_radius(tool: ToolSpec) -> float:
    """Half-extent of the tool across the grasp axis, for footprints and grasps."""
    if tool.kind.value.startswith("socket"):
        return socket_radius(tool.size_mm) + 0.0015
    return 0.007 + tool.size_mm / 16000


# ---------------------------------------------------------------------------
# Scene 001 · the v0.1 hardmount wrench rack (unchanged ids and geometry)
# ---------------------------------------------------------------------------

SCENE_001_TOOLS = tuple(
    ToolSpec(
        id=f"wrench_{size}",
        kind=ToolKind.WRENCH_METRIC,
        size_label=str(size),
        size_mm=float(size),
        length=wrench_length(size),
        home_holder=f"slot_{size}",
    )
    for size in SIZES
)

SCENE_001_HOLDERS = tuple(
    HolderSpec(
        id=f"slot_{size}",
        kind=StorageKind.BENCH_SLOT,
        tool_id=f"wrench_{size}",
        position=(RACK_X, (index - 2.5) * 0.095, RACK_TOP + THICKNESS / 2),
        yaw=0.0,
        arm_id="arm1",
    )
    for index, size in enumerate(SIZES)
)

# ---------------------------------------------------------------------------
# Scene 002 · expanded workshop
# ---------------------------------------------------------------------------

METRIC_WRENCHES = tuple(range(8, 20))  # 8..19 mm, 12 wrenches
SAE_WRENCH_SIZES = (
    ("1/4", "quarter", 6.35),
    ("5/16", "five_sixteenths", 7.9375),
    ("3/8", "three_eighths", 9.525),
    ("7/16", "seven_sixteenths", 11.1125),
    ("1/2", "half", 12.7),
    ("9/16", "nine_sixteenths", 14.2875),
    ("5/8", "five_eighths", 15.875),
    ("11/16", "eleven_sixteenths", 17.4625),
    ("3/4", "three_quarters", 19.05),
)
METRIC_SOCKETS = (8, 10, 11, 13, 14, 17)
SAE_SOCKET_SIZES = SAE_WRENCH_SIZES[:6]  # 1/4 .. 9/16

# Wall pegs: two rows of six behind arm 1's zone. A hanging wrench's centre sits one
# ring-offset below the peg, on the peg's vertical plane.
PEG_Y = -0.530  # peg centre; with half-length 0.045, 75 mm protrudes from the wall face
# Rows 0.16 m apart let each upper wrench's jaw rest on the ring below it (overlaps up to 33 mm;
# the carried-tool guard caught wrench_m13 / wrench_m12, seed 1). At 0.20 m every column
# clears by >= 27 mm, the lowest tip stays 27 mm above the bench, and arm 1 still reaches the
# hover, insert, seat, and stand-off poses of every lower peg.
PEG_ROWS = (0.20, 0.42)
PEG_X0 = 0.12
PEG_DX = 0.08
RING_OFFSET = 0.017  # ring centre to body centre, along the tool axis (v0.1 geometry)

SAE_RACK_X = 1.10
SAE_SLOT_PITCH = 0.068  # nine distinct slots in one column along y

RAIL_METRIC_X0 = 0.305
RAIL_METRIC_Y = 0.44
RAIL_SAE_X0 = 1.30  # on the right bay side-shelf, clear of the deploy swing corridor
RAIL_SAE_Y = 0.34
RAIL_DX = 0.043
RAIL_TOP = RACK_TOP  # sockets seat on posts rising from the rail bar


def _wall_peg(size: int, column: int, row: int) -> HolderSpec:
    x = PEG_X0 + column * PEG_DX
    z = PEG_ROWS[row]
    length = wrench_length(size)
    return HolderSpec(
        id=f"wall_m{size}",
        kind=StorageKind.WALL_PEG,
        tool_id=f"wrench_m{size}",
        position=(x, PEG_Y, z - (length / 2 - RING_OFFSET)),
        arm_id="arm1",
        support_body="wall",
    )


def _sae_bench_slot(label: str, slug: str, mm: float, index: int) -> HolderSpec:
    y = (index - (len(SAE_WRENCH_SIZES) - 1) / 2) * SAE_SLOT_PITCH
    return HolderSpec(
        id=f"bench_sae_{slug}",
        kind=StorageKind.BENCH_SLOT,
        tool_id=f"wrench_sae_{slug}",
        position=(SAE_RACK_X, y, RACK_TOP + THICKNESS / 2),
        yaw=0.0,
        arm_id="arm2",
        support_body="sae_rack",
    )


def _rail_post(
    prefix: str, size_key: str, index: int, x0: float, y: float, mm: float
) -> HolderSpec:
    return HolderSpec(
        id=f"rail_{prefix}{size_key}",
        kind=StorageKind.RAIL_POST,
        tool_id=f"socket_{prefix}{size_key}",
        position=(x0 + index * RAIL_DX, y, RAIL_TOP + socket_height(mm) / 2),
        arm_id="arm1" if prefix == "m" else "arm2",
        support_body="rail_metric" if prefix == "m" else "rail_sae",
    )


_scene002_tools: list[ToolSpec] = []
_scene002_holders: list[HolderSpec] = []

for column in range(6):
    for row in range(2):
        size = METRIC_WRENCHES[column * 2 + row]  # small sizes low, large sizes high
        _scene002_tools.append(
            ToolSpec(
                id=f"wrench_m{size}",
                kind=ToolKind.WRENCH_METRIC,
                size_label=str(size),
                size_mm=float(size),
                length=wrench_length(size),
                home_holder=f"wall_m{size}",
                hang_offset=wrench_length(size) / 2 - RING_OFFSET,
            )
        )
        _scene002_holders.append(_wall_peg(size, column, row))

for index, (label, slug, mm) in enumerate(SAE_WRENCH_SIZES):
    _scene002_tools.append(
        ToolSpec(
            id=f"wrench_sae_{slug}",
            kind=ToolKind.WRENCH_SAE,
            size_label=label,
            size_mm=mm,
            length=wrench_length(mm),
            home_holder=f"bench_sae_{slug}",
        )
    )
    _scene002_holders.append(_sae_bench_slot(label, slug, mm, index))

for index, size in enumerate(METRIC_SOCKETS):
    _scene002_tools.append(
        ToolSpec(
            id=f"socket_m{size}",
            kind=ToolKind.SOCKET_METRIC,
            size_label=str(size),
            size_mm=float(size),
            length=socket_height(size),
            home_holder=f"rail_m{size}",
        )
    )
    _scene002_holders.append(
        _rail_post("m", str(size), index, RAIL_METRIC_X0, RAIL_METRIC_Y, float(size))
    )

for index, (label, slug, mm) in enumerate(SAE_SOCKET_SIZES):
    _scene002_tools.append(
        ToolSpec(
            id=f"socket_sae_{slug}",
            kind=ToolKind.SOCKET_SAE,
            size_label=label,
            size_mm=mm,
            length=socket_height(mm),
            home_holder=f"rail_sae_{slug}",
        )
    )
    _scene002_holders.append(_rail_post("sae_", slug, index, RAIL_SAE_X0, RAIL_SAE_Y, mm))

# ---------------------------------------------------------------------------
# Long tools: torpedo levels and pry bars, stored flat in a slotted tray
# ---------------------------------------------------------------------------

# Feature 004: gripped off-centre by a two-finger gripper, long tools pivoted and slid off
# wall pegs, so (operator decision) they lie flat in a tray within arm 1's reach.
LEVEL_WIDTH = 0.020
LEVEL_THICK = 0.014
LEVEL_HANG_INSET = 0.018  # hang-hole centre distance from the tool end
PRY_WIDTH = 0.016
PRY_THICK = 0.007
PRY_HANG_INSET = 0.020
LEVEL_SIZES = (("230", 0.230), ("300", 0.300))
PRY_SIZES = (("200", 0.200), ("260", 0.260))
LONG_TRAY_X = 0.03
LONG_TRAY_Y0 = 0.40
LONG_TRAY_PITCH = 0.068
LONG_TRAY_ORDER = ("level_230", "level_300", "pry_bar_200", "pry_bar_260")


def _tray_slot(tool: ToolSpec) -> HolderSpec:
    half = LEVEL_THICK / 2 if tool.kind is ToolKind.LEVEL else PRY_THICK / 2
    y = LONG_TRAY_Y0 + LONG_TRAY_ORDER.index(tool.id) * LONG_TRAY_PITCH
    return HolderSpec(
        id=f"tray_{tool.id}",
        kind=StorageKind.BENCH_SLOT,
        tool_id=tool.id,
        position=(LONG_TRAY_X, y, RACK_TOP + half),
        arm_id="arm1",
        support_body="long_tool_tray",
    )


for label, length in LEVEL_SIZES:
    tool = ToolSpec(
        id=f"level_{label}",
        kind=ToolKind.LEVEL,
        size_label=f"{label} mm",
        size_mm=length * 1000,
        length=length,
        home_holder=f"tray_level_{label}",
        hang_offset=length / 2 - LEVEL_HANG_INSET,
    )
    _scene002_tools.append(tool)
    _scene002_holders.append(_tray_slot(tool))

for label, length in PRY_SIZES:
    tool = ToolSpec(
        id=f"pry_bar_{label}",
        kind=ToolKind.PRY_BAR,
        size_label=f"{label} mm",
        size_mm=length * 1000,
        length=length,
        home_holder=f"tray_pry_bar_{label}",
        hang_offset=length / 2 - PRY_HANG_INSET,
    )
    _scene002_tools.append(tool)
    _scene002_holders.append(_tray_slot(tool))

# A hang point is required for anything stored on a wall peg.
for _holder in _scene002_holders:
    if _holder.kind is StorageKind.WALL_PEG:
        _tool = next(t for t in _scene002_tools if t.id == _holder.tool_id)
        if _tool.hang_offset <= 0:
            raise ValueError(f"{_tool.id} is wall-mounted but declares no hang point.")

# Emulated asset tags: declared identity metadata for the expanded workshop tools.
_scene002_tools = [
    replace(tool, tag_id=f"E200-{index:03d}") for index, tool in enumerate(_scene002_tools)
]

SCENE_002_TOOLS = tuple(_scene002_tools)
SCENE_002_HOLDERS = tuple(_scene002_holders)

# Handoff pad (feature 004): two staging spots where both arms' reach overlaps, measured
# reachable by both arms at hover and grasp height on both grasp axes.
PAD_X = 0.72
SCENE_002_PAD = HandoffPad(
    body="handoff_pad",
    spots=(
        StagingSpot("pad_left", (PAD_X, -0.12, RACK_TOP), math.pi / 2),
        StagingSpot("pad_right", (PAD_X, 0.12, RACK_TOP), math.pi / 2),
    ),
)


# Wall-peg tools are gripped this far from their centre, away from the hang point, so the
# hand hangs between peg rows instead of among neighbouring pegs (wrench_m8, pry bars).
PEG_GRASP_SHIFT = 0.03


def grip_shift(tool: ToolSpec, holder: HolderSpec) -> float:
    """Grip point along the tool axis (toward +x, away from the hang hole), in metres."""
    return PEG_GRASP_SHIFT if holder.kind is StorageKind.WALL_PEG else 0.0


def rest_half_height(tool: ToolSpec) -> float:
    """Height of a resting tool's centre above its support: flat tools, upright sockets."""
    if tool.kind.value.startswith("socket"):
        return tool.length / 2
    if tool.kind is ToolKind.LEVEL:
        return LEVEL_THICK / 2
    if tool.kind is ToolKind.PRY_BAR:
        return PRY_THICK / 2
    return THICKNESS / 2


_WRENCH_HOLDER_KINDS = (StorageKind.BENCH_SLOT, StorageKind.WALL_PEG)


def validate_catalog(tools: tuple[ToolSpec, ...], holders: tuple[HolderSpec, ...]) -> None:
    """Raise ValueError unless the catalog is internally consistent (spec FR-006)."""
    tool_ids = [tool.id for tool in tools]
    holder_ids = [holder.id for holder in holders]
    if len(set(tool_ids)) != len(tool_ids):
        raise ValueError("Duplicate tool ids in catalog.")
    if len(set(holder_ids)) != len(holder_ids):
        raise ValueError("Duplicate holder ids in catalog.")
    if sorted(tool_ids) != sorted(holder.tool_id for holder in holders):
        raise ValueError("Every tool needs exactly one home holder.")
    holder_by_id = {holder.id: holder for holder in holders}
    for tool in tools:
        holder = holder_by_id[tool.home_holder]
        if tool.kind.value.startswith("socket"):
            ok = holder.kind is StorageKind.RAIL_POST
        else:
            ok = holder.kind in _WRENCH_HOLDER_KINDS
        if not ok:
            raise ValueError(f"{tool.id} ({tool.kind.value}) cannot live in a {holder.kind.value}.")
