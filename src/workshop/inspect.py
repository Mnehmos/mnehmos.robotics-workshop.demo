"""Tool inspection booth: one catalog tool at a time under studio light.

Presentation only: the tool drops and settles under real physics; nothing is welded
or posed live. Mouse drag orbits, scroll zooms, Left/Right cycles the catalog.
"""

import math
import time

import glfw
import mujoco
import numpy as np
from PIL import Image, ImageDraw

from workshop.display import (
    CYAN,
    GROUP_LABELS,
    LINE,
    MUTED,
    PANEL,
    WHITE,
    font,
    visual_options,
)
from workshop.robotics.scene import build_showcase
from workshop.scenes import get_scene

GOLDEN = 2.399963229728653
PANEL_WIDTH = 380


class Inspector:
    def __init__(self, scene_id: str = "002", *, visible: bool = True):
        self.manifest = get_scene(scene_id)
        self.index = 0
        self.drops = 0
        self.last_mouse = (0.0, 0.0)
        self.dragging = False
        if not glfw.init():
            raise RuntimeError("GLFW could not initialize; the booth needs a display.")
        glfw.window_hint(glfw.SAMPLES, 4)
        glfw.window_hint(glfw.VISIBLE, glfw.TRUE if visible else glfw.FALSE)
        self.window = glfw.create_window(1200, 820, "Mnehmos | Tool Booth", None, None)
        if not self.window:
            glfw.terminate()
            raise RuntimeError("Could not create an OpenGL window for the booth.")
        glfw.make_context_current(self.window)
        glfw.swap_interval(1)
        glfw.set_key_callback(self.window, self.key)
        glfw.set_scroll_callback(self.window, self.scroll)
        glfw.set_mouse_button_callback(self.window, self.mouse_button)
        glfw.set_cursor_pos_callback(self.window, self.mouse_move)
        self.options = visual_options()
        self.camera = mujoco.MjvCamera()
        self.world_scene: mujoco.MjvScene | None = None
        self.context: mujoco.MjrContext | None = None
        self.load(0)

    # ------------------------------------------------------------------ tools

    @property
    def tool(self):
        return self.manifest.tools[self.index]

    def load(self, index: int) -> None:
        self.index = index % len(self.manifest.tools)
        tool = self.tool
        self.model = mujoco.MjModel.from_xml_string(build_showcase(tool, self.manifest, self.index))
        self.data = mujoco.MjData(self.model)
        if self.world_scene is not None:
            self.context.free()
        self.world_scene = mujoco.MjvScene(self.model, maxgeom=2000)
        self.context = mujoco.MjrContext(self.model, mujoco.mjtFontScale.mjFONTSCALE_150)
        self.drops = 0
        self.drop()
        self.reset_camera()

    def drop(self) -> None:
        """Re-drop the tool from a raised pose; the resting pose comes from physics."""
        self.drops += 1
        tool = self.tool
        qpos = self.data.joint(f"free_{tool.id}").qpos
        height = 0.10 + 0.03 * (self.drops % 3)
        qpos[:3] = [0.0, 0.0, height]
        yaw = (self.drops * GOLDEN) % math.tau
        qpos[3:] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.data.joint(f"free_{tool.id}").qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)

    def reset_camera(self) -> None:
        self.camera.lookat[:] = [0.0, 0.0, 0.045]
        self.camera.distance = 0.62
        self.camera.azimuth = 135
        self.camera.elevation = -24

    # ------------------------------------------------------------------ input

    def key(self, window, key, scancode, action, mods):
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_M:
            glfw.set_window_should_close(window, True)  # back to the launcher menu
        elif key == glfw.KEY_RIGHT:
            self.load(self.index + 1)
        elif key == glfw.KEY_LEFT:
            self.load(self.index - 1)
        elif key == glfw.KEY_R:
            self.drop()
        elif key == glfw.KEY_C:
            self.reset_camera()

    def scroll(self, window, xoffset, yoffset):
        self.camera.distance = float(
            np.clip(self.camera.distance * (1 - 0.08 * yoffset), 0.18, 1.6)
        )

    def mouse_button(self, window, button, action, mods):
        if button == glfw.MOUSE_BUTTON_LEFT:
            self.dragging = action == glfw.PRESS
            self.last_mouse = glfw.get_cursor_pos(window)

    def mouse_move(self, window, x, y):
        if self.dragging:
            self.camera.azimuth -= (x - self.last_mouse[0]) * 0.35
            self.camera.elevation = float(
                np.clip(self.camera.elevation - (y - self.last_mouse[1]) * 0.30, -89, -3)
            )
        self.last_mouse = (x, y)

    # -------------------------------------------------------------- rendering

    def panel(self, width: int, height: int) -> np.ndarray:
        image = Image.new("RGB", (width, height), PANEL)
        draw = ImageDraw.Draw(image)
        margin = 30
        tool = self.tool
        holder = self.manifest.holder_for(tool.id)
        draw.text((margin, 30), "TOOL BOOTH", font=font(12, True), fill=CYAN)
        draw.text(
            (margin, 54),
            f"WORKCELL {self.manifest.id}  /  {self.manifest.title}",
            font=font(13),
            fill=MUTED,
        )
        draw.line((margin, 88, width - margin, 88), fill=LINE)
        draw.text((margin, 112), tool.id, font=font(24, True), fill=WHITE)
        kind = GROUP_LABELS.get(tool.kind.value, tool.kind.value)
        draw.text((margin, 150), f"{kind}  ·  {tool.size_label}", font=font(15), fill=CYAN)
        rows = (
            ("LENGTH", f"{tool.length * 1000:.0f} mm"),
            ("HANG POINT", f"{tool.hang_offset * 1000:.0f} mm" if tool.hang_offset else "—"),
            ("HOME", holder.id),
            ("STORAGE", holder.kind.value.replace("_", " ")),
            ("EMULATED TAG", tool.tag_id or "—"),
        )
        y = 196
        for label, value in rows:
            draw.text((margin, y), label, font=font(11, True), fill=MUTED)
            draw.text((margin, y + 18), value, font=font(16), fill=WHITE)
            y += 62
        draw.line((margin, y + 4, width - margin, y + 4), fill=LINE)
        draw.text(
            (margin, y + 22),
            f"TOOL {self.index + 1} / {len(self.manifest.tools)}",
            font=font(13, True),
            fill=CYAN,
        )
        draw.text(
            (margin, height - 96),
            "←  →   previous / next tool\n"
            "DRAG   rotate        SCROLL   zoom\n"
            "R   re-drop          C   reset view\n"
            "M   back to menu     ESC   close",
            font=font(12),
            fill=MUTED,
            spacing=7,
        )
        draw.line((0, 0, 0, height), fill=LINE)
        return np.array(image)

    def draw(self) -> None:
        width, height = glfw.get_framebuffer_size(self.window)
        logical_width, _ = glfw.get_window_size(self.window)
        scale = width / max(logical_width, 1)
        panel = round(PANEL_WIDTH * scale)
        viewport = mujoco.MjrRect(0, 0, max(1, width - panel), height)
        mujoco.mjv_updateScene(
            self.model,
            self.data,
            self.options,
            None,
            self.camera,
            mujoco.mjtCatBit.mjCAT_ALL,
            self.world_scene,
        )
        mujoco.mjr_render(viewport, self.world_scene, self.context)
        panel_image = self.panel(PANEL_WIDTH, round(height / scale))
        if scale != 1:
            panel_image = np.array(
                Image.fromarray(panel_image).resize((panel, height), Image.Resampling.LANCZOS)
            )
        rectangle = mujoco.MjrRect(width - panel, 0, panel, height)
        mujoco.mjr_drawPixels(
            np.ascontiguousarray(panel_image[::-1]).ravel(), None, rectangle, self.context
        )
        glfw.swap_buffers(self.window)

    def show(self) -> None:
        try:
            while not glfw.window_should_close(self.window):
                for _ in range(8):  # 16 ms of physics per frame: real-time settle
                    mujoco.mj_step(self.model, self.data)
                self.draw()
                glfw.poll_events()
                time.sleep(0.004)
        finally:
            self.context.free()
            glfw.destroy_window(self.window)
            glfw.terminate()
