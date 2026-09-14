"""Presentation of the real MuJoCo state. Never advances or changes physics."""

import textwrap
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from workshop.robotics.scene import PALETTE

BACKGROUND = "#0d1720"
PANEL = "#12212b"
LINE = "#283944"
WHITE = "#e5eef1"
MUTED = "#92a7b4"
CYAN = "#63ded0"


@lru_cache(maxsize=32)
def font(size: int, bold: bool = False):
    candidates = (
        ["C:/Windows/Fonts/seguisb.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"]
        if bold
        else ["C:/Windows/Fonts/segoeui.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"]
    )
    for candidate in candidates:
        if Path(candidate).exists():
            return ImageFont.truetype(candidate, size)
    return ImageFont.load_default(size=size)


def make_camera(preset: int = 0, scene: str = "001") -> mujoco.MjvCamera:
    camera = mujoco.MjvCamera()
    if scene == "002":
        # View the front of the back wall and include the arm stowed below the bay.
        camera.lookat[:] = [0.85, 0, -0.23]
        camera.distance = 3.6
        camera.azimuth = 225
        camera.elevation = -30
        if preset == 1:
            camera.lookat[:] = [0.55, 0, 0.01]
            camera.distance = 1.85
            camera.azimuth = 180
            camera.elevation = -89
        elif preset == 2:
            camera.lookat[:] = [0.62, -0.30, 0.20]
            camera.distance = 1.60
            camera.azimuth = 235
            camera.elevation = -24
        return camera
    camera.lookat[:] = [0.32, 0, 0.22]
    camera.distance = 1.95
    camera.azimuth = 135
    camera.elevation = -37
    if preset == 1:
        camera.lookat[:] = [0.43, 0, 0.01]
        camera.distance = 1.40
        camera.azimuth = 180
        camera.elevation = -89
    elif preset == 2:
        camera.lookat[:] = [0.50, 0, 0.07]
        camera.distance = 1.40
        camera.azimuth = 95
        camera.elevation = -28
    return camera


def visual_options() -> mujoco.MjvOption:
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0  # Menagerie's collision meshes overlap its visual meshes.
    options.sitegroup[:] = 0
    return options


@lru_cache(maxsize=8)
def header(width: int, seed: int) -> np.ndarray:
    image = Image.new("RGB", (width, 96), BACKGROUND)
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((28, 29, 62, 63), radius=9, fill=CYAN)
    draw.line([(37, 51), (37, 40), (45, 48), (53, 40), (53, 51)], fill=BACKGROUND, width=3)
    draw.text((78, 20), "MNEHMOS  /  ROBOTIC WORKSHOP", font=font(12, True), fill=MUTED)
    draw.text((77, 40), "A place for every tool.", font=font(27, True), fill=WHITE)
    draw.text((width - 267, 28), "PHYSICS LIVE", font=font(12, True), fill=CYAN)
    draw.ellipse((width - 285, 33, width - 279, 39), fill=CYAN)
    draw.text((width - 267, 47), f"SEED  {seed:06d}", font=font(13), fill=MUTED)
    draw.line((0, 95, width, 95), fill=LINE)
    return np.array(image)


GROUP_LABELS = {
    "wrench_metric": "Metric wrenches",
    "wrench_sae": "SAE wrenches",
    "socket_metric": "Metric sockets",
    "socket_sae": "SAE sockets",
    "level": "Levels",
    "pry_bar": "Pry bars",
}
GROUP_COLORS = {
    "wrench_metric": CYAN,
    "wrench_sae": "#8fb7e8",
    "socket_metric": "#c9a4e6",
    "socket_sae": "#e8b06a",
    "level": "#8fd0a0",
    "pry_bar": "#e08a8a",
}


def sidebar(width: int, height: int, run, paused: bool, speed: float) -> np.ndarray:
    image = Image.new("RGB", (width, height), PANEL)
    draw = ImageDraw.Draw(image)
    margin = 28
    state = run.adapter.observe(commit=False)  # a UI poll must never change the executor
    manifest = run.adapter.manifest
    draw.text((margin, 27), f"WORKCELL {manifest.id}", font=font(12, True), fill=CYAN)
    draw.text((margin, 52), manifest.title, font=font(21, True), fill=WHITE)
    arms = len(manifest.arms)
    draw.text(
        (margin, 83),
        f"{arms} arm{'s' if arms != 1 else ''}  /  {len(manifest.tools)} tools  /  "
        f"{run.adapter.profile_name}",
        font=font(13),
        fill=MUTED,
    )
    draw.line((margin, 114, width - margin, 114), fill=LINE)
    title = {
        "ready": "Ready to clear.",
        "running": "Putting things in order.",
        "complete": "Everything in its place.",
        "failed": "Run stopped.",
        "cancelled": "Run cancelled.",
    }[run.status]
    if paused and run.status == "running":
        title = "Paused. Take a closer look."
    draw.text((margin, 133), title, font=font(19, True), fill=WHITE)
    total = state.total_tools
    draw.text((margin, 166), f"{state.stored_count}", font=font(52, True), fill=CYAN)
    draw.text((margin + 52, 194), f"/ {total} tools verified", font=font(15), fill=MUTED)
    draw.rounded_rectangle((margin, 238, width - margin, 243), radius=2, fill=LINE)
    if state.stored_count:
        draw.rounded_rectangle(
            (margin, 238, margin + (width - margin * 2) * state.stored_count / total, 243),
            radius=2,
            fill=CYAN,
        )
    y = 262
    if total <= 8:
        draw.text((margin, y), "TOOL", font=font(11, True), fill=MUTED)
        draw.text((width - 111, y), "LOCATION", font=font(11, True), fill=MUTED)
        for index, tool in enumerate(state.tools):
            row = y + 33 + index * 43
            color = tuple(int(v * 255) for v in PALETTE[index % len(PALETTE)])
            draw.rounded_rectangle((margin, row + 3, margin + 5, row + 23), radius=2, fill=color)
            draw.text((margin + 19, row), f"{tool.size_label} mm", font=font(17, True), fill=WHITE)
            status = "In holder" if tool.stored else "In gripper" if tool.held else "On bench"
            draw.text(
                (width - 112, row + 2), status, font=font(13), fill=CYAN if tool.stored else MUTED
            )
            if index < total - 1:
                draw.line((margin + 19, row + 35, width - margin, row + 35), fill=LINE)
    else:
        groups: dict[str, list] = {}
        for tool in state.tools:
            groups.setdefault(tool.kind, []).append(tool)
        for kind, members in groups.items():
            stored = sum(tool.stored for tool in members)
            label = GROUP_LABELS.get(kind, kind)
            color = GROUP_COLORS.get(kind, CYAN)
            draw.text((margin, y), label, font=font(13, True), fill=WHITE)
            draw.text((width - 74, y), f"{stored}/{len(members)}", font=font(13, True), fill=color)
            draw.rounded_rectangle((margin, y + 21, width - margin, y + 25), radius=2, fill=LINE)
            if stored:
                draw.rounded_rectangle(
                    (margin, y + 21, margin + (width - margin * 2) * stored / len(members), y + 25),
                    radius=2,
                    fill=color,
                )
            y += 34
        # Show only as many as fit above the action block (short windows overlapped it).
        room = max(0, (height - 230 - (96 if len(manifest.arms) > 1 else 46) - y - 48) // 19)
        remaining = [tool for tool in state.tools if not tool.stored and not tool.held]
        remaining = remaining[: min(8, room)]
    if total > 8 and remaining:
        y += 6
        draw.text((margin, y), f"NEXT UP ({len(remaining)} shown)", font=font(11, True), fill=MUTED)
        y += 18
        for tool in remaining:
            draw.text(
                (margin, y),
                f"{GROUP_LABELS[tool.kind].split()[0]} {tool.size_label}",
                font=font(12),
                fill=WHITE,
            )
            y += 19
    bottom = height - 230
    multi_arm = len(manifest.arms) > 1
    top = bottom - (128 if multi_arm else 46)
    if top > y + 24:
        draw.line((margin, top, width - margin, top), fill=LINE)
        draw.text((margin, top + 14), "CURRENT ACTION", font=font(11, True), fill=MUTED)
        if not run.error and multi_arm:  # the error takes this space; drawing both overlapped
            # One line per arm, since both arms act at once, then the handoff progress.
            for index, arm in enumerate(manifest.arms):
                row = top + 36 + index * 22
                action = run.adapter.arm_phases.get(arm.id) or state.arm_states.get(arm.id, "")
                safety = getattr(run.adapter, "awareness", None)
                if safety and safety.states.get(arm.id, "moving") != "moving":
                    action = safety.states[arm.id].upper() + " " + action
                draw.text((margin, row), f"ARM {index + 1}", font=font(12, True), fill=CYAN)
                draw.text((margin + 52, row - 1), action[:30], font=font(13), fill=WHITE)
            handoffs = getattr(run, "handoffs", [])
            stored = sum(event["stored_at"] is not None for event in handoffs)
            occupied = sum(tool is not None for tool in state.pad.values())
            draw.text(
                (margin, top + 84),
                f"HANDOFFS  {len(handoffs)} staged  /  {stored} stored  /  "
                f"pad {occupied}/{len(state.pad)}",
                font=font(11, True),
                fill=MUTED,
            )
            safety = getattr(run.adapter, "awareness", None)
            if safety and safety.incidents:
                incident = safety.incidents[-1]
                draw.text(
                    (margin, top + 105),
                    f"#{incident.id} {incident.kind}: {incident.outcome}"[:42],
                    font=font(11, True),
                    fill="#f3a488",
                )
        elif not run.error:
            draw.text((margin, bottom - 8), run.adapter.phase[:36], font=font(15), fill=WHITE)
    if run.error:
        lines = textwrap.wrap(run.error, 38)
        draw.text(
            (margin, top + 36 if multi_arm else bottom - 8),
            "\n".join(lines[: 4 if multi_arm else 3]),
            font=font(12),
            fill="#f3a488",
            spacing=5,
        )
    else:
        draw.text(
            (margin, bottom + (10 if multi_arm else 4)),
            f"{state.simulation_time:05.1f} s simulated     /     {speed:g}x speed",
            font=font(13),
            fill=MUTED,
        )
    button_y = height - 166
    label = "Start cleanup" if run.status == "ready" else "Pause cleanup"
    if paused and run.status == "running":
        label = "Resume cleanup"
    elif run.status in {"complete", "failed", "cancelled"}:
        label = "Replay this scene"
    draw.rounded_rectangle((margin, button_y, width - margin, button_y + 45), radius=7, fill=CYAN)
    draw.text((width / 2, button_y + 22), label, font=font(15, True), fill=BACKGROUND, anchor="mm")
    draw.rounded_rectangle(
        (margin, button_y + 55, width - margin, button_y + 98), radius=7, outline="#48606e", width=1
    )
    draw.text(
        (width / 2, button_y + 76), "New scattered scene", font=font(14), fill=WHITE, anchor="mm"
    )
    draw.text(
        (margin, height - 37), "SPACE  run / pause        N  next seed", font=font(11), fill=MUTED
    )
    draw.line((0, 0, 0, height), fill=LINE)
    return np.array(image)


@lru_cache(maxsize=4)
def footer(width: int) -> np.ndarray:
    image = Image.new("RGB", (width, 44), BACKGROUND)
    draw = ImageDraw.Draw(image)
    draw.line((0, 0, width, 0), fill=LINE)
    draw.text(
        (25, 14),
        "DRAG  orbit     SCROLL  zoom     C  camera     R  reset     X  stop     S  snapshot"
        "     V  record     M  menu",
        font=font(11),
        fill=MUTED,
    )
    draw.text((width - 146, 14), "MuJoCo  /  v0.1", font=font(11), fill=CYAN)
    return np.array(image)


MENU_TOP = 196


def menu_layout(width: int, height: int, count: int) -> list[tuple[int, int, int, int]]:
    """Scene card rectangles in logical pixels, shared by drawing and click hit-testing."""
    card_width = min(900, width - 96)
    left = (width - card_width) // 2
    gap = 18
    available = height - MENU_TOP - 120
    card_height = max(96, min(176, (available - gap * (count - 1)) // max(count, 1)))
    return [
        (left, top, left + card_width, top + card_height)
        for top in (MENU_TOP + index * (card_height + gap) for index in range(count))
    ]


def menu_screen(width: int, height: int, menu, notice: str = "", error: bool = False) -> np.ndarray:
    """The launch menu: every scene (and its clutter variant) plus the tool booth."""
    image = Image.new("RGB", (width, height), BACKGROUND)
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((28, 29, 62, 63), radius=9, fill=CYAN)
    draw.line([(37, 51), (37, 40), (45, 48), (53, 40), (53, 51)], fill=BACKGROUND, width=3)
    draw.text((78, 20), "MNEHMOS  /  ROBOTIC WORKSHOP", font=font(12, True), fill=MUTED)
    draw.text((77, 40), "A place for every tool.", font=font(27, True), fill=WHITE)
    draw.line((0, 95, width, 95), fill=LINE)
    cards = menu_layout(width, height, len(menu.entries))
    left = cards[0][0]
    draw.text((left, 126), "CHOOSE A WORKCELL", font=font(12, True), fill=CYAN)
    draw.text((left, 147), "Every scene runs live in MuJoCo physics.", font=font(15), fill=MUTED)
    for index, (entry, (x0, y0, x1, y1)) in enumerate(zip(menu.entries, cards)):
        chosen = index == menu.index
        booth = entry.kind == "booth"
        accent = "#8fd0a0" if booth else CYAN
        draw.rounded_rectangle(
            (x0, y0, x1, y1),
            radius=10,
            fill=PANEL,
            outline=accent if chosen else LINE,
            width=2 if chosen else 1,
        )
        if chosen:
            draw.rounded_rectangle((x0 + 10, y0 + 18, x0 + 15, y1 - 18), radius=2, fill=accent)
        pad = x0 + 34
        draw.text(
            (pad, y0 + 18),
            entry.tag,
            font=font(12, True),
            fill=accent if chosen else MUTED,
        )
        if entry.manifest is not None and not booth:
            arms = len(entry.manifest.arms)
            draw.text(
                (x1 - 30, y0 + 18),
                f"{arms} arm{'s' if arms != 1 else ''}  /  {len(entry.manifest.tools)} tools",
                font=font(13),
                fill=MUTED,
                anchor="ra",
            )
        else:
            draw.text(
                (x1 - 30, y0 + 18),
                f"{len(entry.manifest.tools) if entry.manifest else 0} tools",
                font=font(13),
                fill=MUTED,
                anchor="ra",
            )
        draw.text((pad, y0 + 38), entry.title, font=font(24, True), fill=WHITE)
        y = y0 + 76
        for line in textwrap.wrap(entry.blurb, 90)[:2]:
            draw.text((pad, y), line, font=font(14), fill=MUTED)
            y += 21
        if booth:
            draw.text(
                (pad, y + 4),
                "Goal:  review any tool's geometry, identity, and storage at a glance.",
                font=font(13),
                fill=WHITE,
            )
            draw.text(
                (pad, y + 26),
                "PRESENTATION  -  real physics; no robot, no run, no planner",
                font=font(12, True),
                fill="#8fd0a0",
            )
        elif entry.manifest is not None:
            draw.text(
                (pad, y + 4), f"Goal:  {entry.manifest.capability}", font=font(13), fill=WHITE
            )
            note = (
                entry.manifest.note
                if not entry.clutter
                else "CLUTTER  -  overlapping piles to sift"
            )
            if note:
                draw.text((pad, y + 26), note, font=font(12, True), fill="#e8b06a")
    if notice:
        draw.text(
            (left, cards[-1][3] + 24),
            notice[:140],
            font=font(14, True),
            fill="#f3a488" if error else CYAN,
        )
    draw.line((0, height - 44, width, height - 44), fill=LINE)
    draw.text(
        (25, height - 30),
        "↑ ↓  choose     ENTER / CLICK  start     ESC  quit     M  back to this menu from a scene",
        font=font(11),
        fill=MUTED,
    )
    draw.text((width - 146, height - 30), "MuJoCo  /  v0.2", font=font(11), fill=CYAN)
    return np.array(image)
