"""Launcher menu: registered scenes (plus clutter variants) and the tool booth.

Pure state, no rendering or physics; the viewer draws it and acts on the selection.
Adding a scene to the registry or a demo to ``build_entries`` makes it appear here.
"""

from dataclasses import dataclass

from workshop.scenes import SCENES
from workshop.world.models import SceneManifest


def booth_scene(scenes: tuple[SceneManifest, ...] = SCENES) -> SceneManifest:
    """The scene the booth inspects by default: the largest declared catalog."""
    return max(scenes, key=lambda scene: len(scene.tools))


@dataclass(frozen=True)
class MenuEntry:
    kind: str  # "scene" | "booth"
    title: str
    blurb: str
    tag: str
    manifest: SceneManifest | None = None
    clutter: bool = False

    @property
    def id(self) -> str:
        return self.manifest.id if self.manifest is not None else "booth"


def build_entries(scenes: tuple[SceneManifest, ...]) -> tuple[MenuEntry, ...]:
    entries: list[MenuEntry] = []
    for scene in scenes:
        entries.append(
            MenuEntry(
                kind="scene",
                title=scene.title,
                blurb=scene.blurb,
                tag=f"WORKCELL {scene.id}",
                manifest=scene,
            )
        )
        if scene.clutter is not None:
            entries.append(
                MenuEntry(
                    kind="scene",
                    title=f"{scene.title} · clutter",
                    blurb="Same workshop seeded with overlapping piles the planner must sift.",
                    tag=f"WORKCELL {scene.id} · CLUTTER",
                    manifest=scene,
                    clutter=True,
                )
            )
    target = booth_scene(scenes)
    entries.append(
        MenuEntry(
            kind="booth",
            title="Tool booth",
            blurb="Inspect every catalog tool alone: drag to rotate, scroll to zoom.",
            tag="BOOTH",
            manifest=target,
        )
    )
    return tuple(entries)


class Menu:
    def __init__(self, scenes: tuple[SceneManifest, ...] = SCENES, index: int = 0):
        if not scenes:
            raise ValueError("The launch menu needs at least one scene.")
        self.scenes = tuple(scenes)
        self.entries = build_entries(self.scenes)
        self.index = 0
        self.select(index)

    @property
    def selected(self) -> MenuEntry:
        return self.entries[self.index]

    def move(self, step: int) -> MenuEntry:
        """Move the cursor, wrapping at either end."""
        self.index = (self.index + int(step)) % len(self.entries)
        return self.selected

    def select(self, index: object) -> bool:
        """Point at a listed entry; anything else leaves the cursor where it was."""
        if isinstance(index, bool) or not isinstance(index, int):
            return False
        if not 0 <= index < len(self.entries):
            return False
        self.index = index
        return True

    def select_id(self, scene_id: str) -> bool:
        """Point at a scene's main entry (never its clutter variant)."""
        for index, entry in enumerate(self.entries):
            if entry.kind == "scene" and not entry.clutter and entry.id == scene_id:
                self.index = index
                return True
        return False
