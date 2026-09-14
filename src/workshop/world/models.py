"""Simulator-independent observations and scene declarations.

All distances are metres; angles are radians. Specs are immutable scene declarations;
States are frozen observations of the live world.
"""

from dataclasses import asdict, dataclass, field
from enum import StrEnum

# v0.1 scene-001 catalog, kept as the canonical source for its manifest (world.catalog).
SIZES = (8, 10, 12, 13, 14, 17)


class StorageKind(StrEnum):
    BENCH_SLOT = "bench_slot"
    WALL_PEG = "wall_peg"
    RAIL_POST = "rail_post"


class ToolKind(StrEnum):
    WRENCH_METRIC = "wrench_metric"
    WRENCH_SAE = "wrench_sae"
    SOCKET_METRIC = "socket_metric"
    SOCKET_SAE = "socket_sae"
    LEVEL = "level"
    PRY_BAR = "pry_bar"


ARM_STOWED = "stowed"
ARM_DEPLOYING = "deploying"
ARM_WORKING = "working"
ARM_STOWING = "stowing"

Box = tuple[tuple[float, float, float], tuple[float, float, float]]


@dataclass(frozen=True)
class Slot:
    """v0.1 bench-slot holder (kept for scene-001 compatibility)."""

    id: str
    tool_id: str
    position: tuple[float, float, float]
    yaw: float = 0.0


@dataclass(frozen=True)
class ToolSpec:
    id: str
    kind: ToolKind
    size_label: str
    size_mm: float
    length: float
    home_holder: str
    hang_offset: float = 0.0  # centre-to-hang-hole distance along the long axis; 0 = not hangable
    tag_id: str = ""  # emulated asset identity (declared metadata; never a sensing claim)


@dataclass(frozen=True)
class HolderSpec:
    id: str
    kind: StorageKind
    tool_id: str
    position: tuple[float, float, float]
    yaw: float = 0.0
    arm_id: str = "arm1"
    support_body: str = "wrench_rack"  # MJCF body whose contact means "supported"


@dataclass(frozen=True)
class ArmSpec:
    id: str
    mount: str  # "fixed" | "pedestal_hinge"
    prefix: str
    workspace: Box
    deployable: bool = False
    stowed_start: bool = False
    base: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class SpawnZone:
    """A legal scatter region for one owning arm's tools."""

    arm_id: str
    kinds: tuple[str, ...]  # tool-kind values allowed to spawn here
    x: tuple[float, float]
    y: tuple[float, float]
    inner: float = 0.31  # minimum horizontal distance from the owning arm's base
    outer: float = 0.80  # maximum horizontal distance from the owning arm's base
    forbidden: tuple[tuple[float, float, float, float], ...] = ()  # x0, x1, y0, y1


@dataclass(frozen=True)
class ScatterProfile:
    name: str  # "clear" | "clutter"
    zones: tuple[SpawnZone, ...]
    piles: int = 0
    depth: int = 1
    # Per-arm reserved parking strips for clutter sifting: ((arm_id, (x0, x1, y0, y1)), ...)
    parking: tuple[tuple[str, tuple[float, float, float, float]], ...] = ()
    # Tools per seed spawned only within reach of the arm that does not store them, and
    # the regions used for those tools (defaults to ``zones``).
    handoff_count: int = 0
    handoff_zones: tuple[SpawnZone, ...] = ()


@dataclass(frozen=True)
class StagingSpot:
    """One place on the handoff pad where a tool may rest in transit between arms."""

    id: str
    position: tuple[float, float, float]  # spot centre on the pad top
    yaw: float = 0.0  # heading for long tools resting on the spot


@dataclass(frozen=True)
class HandoffPad:
    """Shared staging surface both arms reach; tools on it are in transit, never stored."""

    body: str
    spots: tuple[StagingSpot, ...]


@dataclass(frozen=True)
class SceneManifest:
    id: str
    title: str
    blurb: str
    capability: str
    tools: tuple[ToolSpec, ...]
    holders: tuple[HolderSpec, ...]
    arms: tuple[ArmSpec, ...]
    scatter: ScatterProfile
    clutter: ScatterProfile | None = None
    action_bound: int = 18
    note: str = ""  # menu badge stating maturity honestly, e.g. an unverified preview
    shared_zone: tuple[float, float] | None = None  # x band both arms reach (leased)
    pad: HandoffPad | None = None  # shared staging pad for handoffs between arms

    @property
    def tool_ids(self) -> tuple[str, ...]:
        return tuple(tool.id for tool in self.tools)

    def tool(self, tool_id: str) -> ToolSpec:
        return next(tool for tool in self.tools if tool.id == tool_id)

    def holder(self, holder_id: str) -> HolderSpec:
        return next(holder for holder in self.holders if holder.id == holder_id)

    def holder_for(self, tool_id: str) -> HolderSpec:
        return next(holder for holder in self.holders if holder.tool_id == tool_id)

    def arm(self, arm_id: str) -> ArmSpec:
        return next(arm for arm in self.arms if arm.id == arm_id)

    def profile(self, name: str) -> ScatterProfile:
        if name == self.scatter.name:
            return self.scatter
        if self.clutter and name == self.clutter.name:
            return self.clutter
        raise KeyError(f"Scene {self.id} has no scatter profile '{name}'.")

    @property
    def profiles(self) -> tuple[str, ...]:
        names = [self.scatter.name]
        if self.clutter:
            names.append(self.clutter.name)
        return tuple(names)


@dataclass(frozen=True)
class ToolState:
    id: str
    kind: str
    size_label: str
    size_mm: float
    home_holder: str
    position: tuple[float, float, float]
    yaw: float
    speed: float
    stored: bool
    held: bool
    blocked_by: tuple[str, ...] = ()
    parked: bool = False
    staged: str | None = None  # staging spot id while resting on the handoff pad


@dataclass(frozen=True)
class WorkspaceState:
    seed: int
    simulation_time: float
    tools: tuple[ToolState, ...]
    held: dict[str, str | None] = field(default_factory=dict)
    arm_states: dict[str, str] = field(default_factory=dict)
    pad: dict[str, str | None] = field(default_factory=dict)  # spot id -> resting tool

    @property
    def held_tool(self) -> str | None:
        """The single held tool when at most one gripper is loaded (scene 001)."""
        loaded = [tool for tool in self.held.values() if tool]
        return loaded[0] if len(loaded) == 1 else None

    @property
    def misplaced_wrenches(self) -> tuple[ToolState, ...]:
        return tuple(tool for tool in self.tools if not tool.stored)

    misplaced_tools = misplaced_wrenches

    @property
    def stored_count(self) -> int:
        return sum(tool.stored for tool in self.tools)

    @property
    def total_tools(self) -> int:
        return len(self.tools)

    def to_dict(self) -> dict:
        return asdict(self)
