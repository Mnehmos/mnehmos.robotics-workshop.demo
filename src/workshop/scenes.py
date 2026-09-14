"""The scene registry: one manifest per selectable demo, the menu's single source.

Adding a demo means appending a manifest here (and its composer support); the menu,
CLI, planner bounds, and sidebar all read from this registry. Scene ids are stable
public keys used by `--scene` and run reports.
"""

from dataclasses import replace

from workshop.world.catalog import (
    SCENE_001_HOLDERS,
    SCENE_001_TOOLS,
    SCENE_002_HOLDERS,
    SCENE_002_PAD,
    SCENE_002_TOOLS,
    validate_catalog,
)
from workshop.world.models import ArmSpec, ScatterProfile, SceneManifest, SpawnZone


class SceneNotFoundError(KeyError):
    """No scene is registered under the requested id."""


SCENE_001 = SceneManifest(
    id="001",
    title="Hardmount wrench rack",
    blurb="One fixed arm returns six scattered metric wrenches to a bench rack.",
    capability="Six seeded wrenches returned to their correct holders.",
    tools=SCENE_001_TOOLS,
    holders=SCENE_001_HOLDERS,
    arms=(
        ArmSpec(
            id="arm1",
            mount="fixed",
            prefix="",
            workspace=((0.10, 0.77), (-0.43, 0.43), (0.008, 0.50)),
        ),
    ),
    scatter=ScatterProfile(
        name="clear",
        zones=(
            SpawnZone(arm_id="arm1", kinds=("wrench_metric",), x=(0.20, 0.48), y=(-0.36, 0.36)),
        ),
    ),
    clutter=None,
    action_bound=18,
)

# Scene 002 zones: metric tools scatter around arm 1, SAE tools in the far zone that
# arm 2 owns. Forbidden rectangles keep spawns clear of storage and the parking strips
# (forbidden areas are kept tight — spawn density is the binding constraint; see
# docs/decisions/002-expanded-workshop.md). The bench ends in an open bay (x 1.28..1.60)
# where arm 2's pedestal lives; the deploy swing sweeps beyond the bench, so nothing may
# overhang the bay.
# Arms clipped the wall panel picking tools whose footprint came within 0.08 m of it.
# A hover within the hand's half-width (0.10 m) of the peg tips (y -0.485) swept the hand
# into a peg (seed 0, wrench_m9 at y -0.393), so tools spawn at y >= -0.42 along the wall.
WALL_STANDOFF = (-0.14, 0.66, -0.60, -0.42)
TRAY_AREA = (-0.20, 0.23, 0.35, 0.66)  # long-tool tray, with pick clearance

SCENE_002_ZONES = (
    SpawnZone(
        arm_id="arm1",
        kinds=("wrench_metric", "level", "pry_bar"),
        x=(-0.53, -0.06),
        y=(-0.50, 0.58),
        inner=0.32,
        forbidden=(TRAY_AREA,),
    ),
    SpawnZone(
        arm_id="arm1",
        kinds=("wrench_metric", "socket_metric", "level", "pry_bar"),
        x=(0.10, 0.80),
        y=(-0.46, 0.56),
        inner=0.32,
        outer=0.82,
        forbidden=(
            (0.26, 0.54, 0.38, 0.50),  # metric socket rail
            (0.10, 0.52, -0.48, -0.22),  # arm-1 parking strip
            WALL_STANDOFF,
            TRAY_AREA,
        ),
    ),
    SpawnZone(
        arm_id="arm2",
        kinds=("wrench_sae", "socket_sae"),
        x=(0.66, 1.28),
        y=(-0.60, 0.60),
        inner=0.32,
        forbidden=(
            (0.96, 1.24, -0.32, 0.32),  # SAE slotted rack: nine slots, one column
            WALL_STANDOFF,
        ),
    ),
    SpawnZone(
        arm_id="arm2",
        kinds=("wrench_sae", "socket_sae"),
        x=(1.29, 1.58),
        y=(0.16, 0.52),
        inner=0.30,
        forbidden=((1.27, 1.56, 0.28, 0.40),),  # SAE socket rail on the right bay shelf
    ),
)

# Feature 004: every clear-profile spawn keeps clear of the handoff pad, and handoff tools
# (spawned in the other arm's region) stay beyond the shared band, where their storing arm
# cannot reach. The parking strips only serve clutter sifting, so the clear profile reuses
# that bench; metric sockets may also scatter behind arm 1.
PAD_AREA = (0.66, 0.78, -0.24, 0.24)
SPAWN_REACH = 0.76  # a socket 0.80 m from arm 2's base was out of both arms' reach
SHARED_BAND = (0.62, 0.82, -0.70, 0.70)
PARKING_STRIPS = ((0.10, 0.52, -0.48, -0.22),)
HANDOFF_KINDS = ("wrench_metric", "socket_metric", "wrench_sae", "socket_sae")


def _clear_zone(index: int, zone: SpawnZone) -> SpawnZone:
    kinds = zone.kinds + (("socket_metric",) if index == 0 else ())
    forbidden = tuple(rect for rect in zone.forbidden if rect not in PARKING_STRIPS)
    return replace(
        zone,
        kinds=tuple(dict.fromkeys(kinds)),
        forbidden=forbidden + (PAD_AREA,),
        outer=min(zone.outer, SPAWN_REACH),
    )


SCENE_002_CLEAR_ZONES = tuple(_clear_zone(i, zone) for i, zone in enumerate(SCENE_002_ZONES))
SCENE_002_HANDOFF_ZONES = tuple(
    replace(
        zone,
        kinds=tuple(dict.fromkeys(zone.kinds + HANDOFF_KINDS)),
        forbidden=zone.forbidden + (SHARED_BAND,),
    )
    for zone in SCENE_002_CLEAR_ZONES
)

SCENE_002 = SceneManifest(
    id="002",
    title="Expanded workshop",
    blurb="Two arms clear full metric and SAE wrench and socket sets into wall, "
    "bench, and rail storage — the second arm swivels up from its stowed pedestal.",
    capability="Every tool of the declared catalog returned to its correct holder, "
    "from clear or cluttered scatter, by its zone-owning arm.",
    tools=SCENE_002_TOOLS,
    holders=SCENE_002_HOLDERS,
    arms=(
        ArmSpec(
            id="arm1",
            mount="fixed",
            prefix="",
            workspace=((-0.62, 0.82), (-0.64, 0.64), (0.008, 0.52)),
        ),
        ArmSpec(
            id="arm2",
            mount="pedestal_hinge",
            prefix="a2_",
            workspace=((0.62, 1.95), (-0.64, 0.64), (0.008, 0.52)),
            deployable=True,
            stowed_start=True,
            base=(1.44, 0.0, 0.0),
        ),
    ),
    scatter=ScatterProfile(
        name="clear",
        zones=SCENE_002_CLEAR_ZONES,
        handoff_count=12,
        handoff_zones=SCENE_002_HANDOFF_ZONES,
    ),
    clutter=ScatterProfile(
        name="clutter",
        zones=SCENE_002_ZONES,
        piles=7,
        depth=2,
        parking=(
            ("arm1", (0.10, 0.52, -0.48, -0.22)),
            ("arm2", (1.30, 1.56, -0.48, -0.18)),  # left bay side-shelf
        ),
    ),
    action_bound=140,  # 37 tools x 2, deploy, stow, 12 stagings, and blocker-retry headroom
    note="PREVIEW  -  the full cleanup is not yet verified end to end",
    shared_zone=(0.60, 0.84),
    pad=SCENE_002_PAD,
)

SCENES: tuple[SceneManifest, ...] = (SCENE_001, SCENE_002)

for _scene in SCENES:
    validate_catalog(_scene.tools, _scene.holders)
    for _tool in _scene.tools:
        _holder_arm = next(holder.arm_id for holder in _scene.holders if holder.tool_id == _tool.id)
        if _holder_arm not in {arm.id for arm in _scene.arms}:
            raise ValueError(f"{_scene.id}: {_tool.id} holder belongs to unknown arm.")


def get_scene(scene_id: str) -> SceneManifest:
    for scene in SCENES:
        if scene.id == scene_id:
            return scene
    raise SceneNotFoundError(
        f"Unknown scene '{scene_id}'. Available: {', '.join(scene.id for scene in SCENES)}."
    )
