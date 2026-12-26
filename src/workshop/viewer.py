"""Small interactive GLFW viewer; all visible motion comes from the same physical executor.

The window boots into the scene menu unless launched straight into a scene, and M in a
scene returns to it. The menu is presentation only: choosing a scene builds a fresh
adapter and Run, and leaving a scene cancels its run through the executor's own guard.
"""

import time
from pathlib import Path

import glfw
import mujoco
import numpy as np
from PIL import Image

from workshop.camera import CameraDirector
from workshop.display import (
    footer,
    header,
    make_camera,
    menu_layout,
    menu_screen,
    sidebar,
    visual_options,
)
from workshop.menu import Menu
from workshop.recording import Recorder, recording_path, video_extras_missing
from workshop.robotics.adapter import Cancelled, MujocoAdapter
from workshop.runner import Run

TITLE = "Mnehmos | Robotic Workshop"
# The menu draws pixels before any scene exists, and mjr_drawPixels needs a context.
EMPTY_MODEL = "<mujoco><worldbody/></mujoco>"
FONT_SCALE = mujoco.mjtFontScale.mjFONTSCALE_150
FRAME_SECONDS = 1 / 60
HUD_SECONDS = 0.1
MAX_LAG_SECONDS = 0.25  # beyond this, drop the simulation's timing debt (no fast-forward)


def default_report_path(scene_id: str, controller: str = "baseline") -> Path:
    prefix = "" if scene_id == "001" else f"-{scene_id}"
    if controller != "baseline":
        prefix += f"-{controller}"
    return Path("artifacts") / f"viewer{prefix}-latest.json"


class Viewer:
    def __init__(
        self,
        adapter: MujocoAdapter | None,
        report_path: Path | None = None,
        speed: float = 1.0,
        *,
        visible: bool = True,
        seed: int = 7,
        controller: str = "baseline",
    ):
        self.report_override = report_path
        self.controller = adapter.controller if adapter is not None else controller
        self.launch_seed = adapter.seed if adapter is not None else seed
        self.speed = speed
        self.menu = Menu()
        self.mode = "menu"
        self.menu_notice = ""
        self.menu_error = False
        self.menu_requested = False
        self.launch_requested = False
        self.next_action: str | None = None
        self._menu_key = None
        self._menu_image = None
        self.adapter: MujocoAdapter | None = None
        self.run: Run | None = None
        self.scene = None
        self.context = None
        self._empty_model = None
        self.paused = False
        self.start_requested = False
        self.reset_seed: int | None = None
        self.camera_preset = 0
        self.camera = make_camera(0)
        self.director = None
        self.options = visual_options()
        self.last_mouse = (0.0, 0.0)
        self.dragging = False
        self.last_frame = 0.0
        self.next_frame = 0.0
        self.behind = False
        self._hud_images = {}
        self._sidebar_key = None
        self._sidebar_time = -float("inf")
        self._sidebar_sim_time = None
        self.anchor_wall = time.perf_counter()
        self.anchor_sim = 0.0
        self.snapshot_requested = False
        self.record_armed = False
        self.recorder: Recorder | None = None
        if not glfw.init():
            raise RuntimeError(
                "GLFW could not initialize. Use --headless if no display is available."
            )
        glfw.window_hint(glfw.SAMPLES, 4)
        glfw.window_hint(glfw.VISIBLE, glfw.TRUE if visible else glfw.FALSE)
        self.window = glfw.create_window(1440, 960, TITLE, None, None)
        if not self.window:
            glfw.terminate()
            raise RuntimeError(
                "Could not create an OpenGL window. The headless demo needs no display."
            )
        glfw.set_window_size_limits(self.window, 1120, 900, glfw.DONT_CARE, glfw.DONT_CARE)
        glfw.make_context_current(self.window)
        # The frame deadline in draw() already caps presentation at 60 fps. A vsync swap
        # blocked the physics thread, measured at 30% of wall time in scene 002 at 1x.
        glfw.swap_interval(0)
        glfw.set_key_callback(self.window, self.key)
        glfw.set_scroll_callback(self.window, self.scroll)
        glfw.set_mouse_button_callback(self.window, self.mouse_button)
        glfw.set_cursor_pos_callback(self.window, self.mouse_move)
        if adapter is None:
            self._empty_model = mujoco.MjModel.from_xml_string(EMPTY_MODEL)
            self.context = mujoco.MjrContext(self._empty_model, FONT_SCALE)
        else:
            self.load(adapter)

    @property
    def report_path(self) -> Path:
        return self.report_override or default_report_path(
            self.adapter.manifest.id, self.controller
        )

    # ---------------------------------------------------------------- scenes

    def load(self, adapter: MujocoAdapter):
        """Show a scene: a fresh Run, camera, and GL resources for its model."""
        if self.adapter is not None:
            self.adapter.on_step = None
        if self.context is not None:
            self.context.free()
        self.adapter = adapter
        self.controller = adapter.controller
        self.run = Run(adapter)
        self._hud_images.clear()
        self._sidebar_key = None
        self.behind = False
        self.camera_preset = 0
        self.camera = make_camera(0, adapter.manifest.id)
        self.director = None
        self.scene = mujoco.MjvScene(adapter.model, maxgeom=5000)
        self.context = mujoco.MjrContext(adapter.model, FONT_SCALE)
        self._empty_model = None
        adapter.on_step = self.on_step
        self.menu.select_id(adapter.manifest.id)
        self.paused = False
        self.start_requested = False
        self.reset_seed = None
        self.menu_requested = False
        self.mode = "scene"
        self.reanchor()
        self.update_title()

    def launch(self, entry):
        """Build a fresh adapter for the chosen menu entry; failures stay on the menu."""
        manifest = entry.manifest
        if manifest is None:
            self.set_notice("This entry has no scene to load.", error=True)
            return
        wanted = "clutter" if entry.clutter else "clear"
        same = (
            self.adapter is not None
            and self.adapter.manifest.id == manifest.id
            and self.adapter.profile_name == wanted
        )
        seed = self.adapter.seed if same else self.launch_seed
        self.set_notice(f"Loading {manifest.title}...")
        self.draw_menu()
        try:
            adapter = MujocoAdapter(
                seed, scene=manifest.id, scatter=wanted, controller=self.controller
            )
        except Exception as exc:
            self.set_notice(f"Could not load scene {manifest.id}: {exc}", error=True)
            return
        self.set_notice("")
        self.load(adapter)

    def request_menu(self):
        """Leave the scene; an active run is cancelled and its report saved first."""
        self.menu_requested = True
        if self.run.status == "running":
            self.adapter.cancel_requested = True
            self.paused = False

    def enter_menu(self):
        self.menu_requested = False
        self.start_requested = False
        self.reset_seed = None
        self.paused = False
        self.dragging = False
        self.record_armed = False
        self.mode = "menu"
        self.update_title()

    def set_notice(self, text: str, error: bool = False):
        self.menu_notice = text
        self.menu_error = error

    # ------------------------------------------------------------------- run

    def reanchor(self):
        self.anchor_wall = time.perf_counter()
        self.anchor_sim = float(self.adapter.data.time) if self.adapter else 0.0

    def toggle(self):
        if self.run.status == "running":
            self.paused = not self.paused
            self.reanchor()
        elif self.run.status == "ready":
            self.start_requested = True
        else:
            self.reset_seed = self.adapter.seed
            self.start_requested = True

    def request_reset(self, next_seed: bool = False):
        self.reset_seed = (self.adapter.seed + int(next_seed)) % 2**32
        if self.run.status == "running":
            self.adapter.cancel_requested = True

    # ------------------------------------------------------------- recording

    def update_title(self):
        title = TITLE
        if self.mode == "scene" and self.adapter is not None:
            title += f"  -  {self.adapter.manifest.title}  /  {self.controller}"
        badge = "  [REC]" if self.recorder else "  [REC ARMED]" if self.record_armed else ""
        glfw.set_window_title(self.window, title + badge)

    def toggle_recording(self):
        """Arm capture for the next run; an active capture always finalizes at run end."""
        if self.recorder is not None:
            print("Recording in progress; it finalizes when the run ends.", flush=True)
            return
        if not self.record_armed:
            missing = video_extras_missing()
            if missing:
                print(missing, flush=True)
                return
        self.record_armed = not self.record_armed
        if not self.record_armed:
            message = "Recording disarmed."
        elif self.run.status == "running":
            message = (
                "Recording armed for the next run; this one is already underway "
                "(X to stop it, then Space to replay the scene recorded)."
            )
        else:
            message = "Recording armed: press Space to start the run."
        print(message, flush=True)
        self.update_title()

    def start_recording(self):
        """Open the MP4 at run start; a recording failure never fails the physical run."""
        directory = self.report_path.parent
        directory.mkdir(parents=True, exist_ok=True)
        path = recording_path(directory, self.adapter.manifest.id, self.adapter.seed)
        recorder = None
        try:
            recorder = Recorder(self.run, path, self.speed)
            recorder.capture(True)
            self.recorder = recorder
            print(f"Recording: {path}", flush=True)
        except Exception as exc:
            if recorder is not None:
                recorder.abandon()
            print(f"Recording unavailable; the run continues unrecorded: {exc}", flush=True)
        finally:
            self.record_armed = False
            # The offscreen renderer owns a separate GL context; hand ours back.
            glfw.make_context_current(self.window)
            self.update_title()

    def stop_recording(self):
        recorder, self.recorder = self.recorder, None
        if recorder is None:
            return
        try:
            recorder.finish()
            print(f"Recording saved: {recorder.path}", flush=True)
        except Exception as exc:
            print(f"Recording could not be finalized: {exc}", flush=True)
        finally:
            glfw.make_context_current(self.window)
            self.update_title()

    def capture_frame(self):
        """Render a video frame from the executor's own state; physics is only read."""
        recorder = self.recorder
        frames = recorder.frame_count
        try:
            recorder.capture()
        except Exception as exc:
            self.recorder = None
            recorder.abandon()
            print(f"Recording stopped; the run continues unrecorded: {exc}", flush=True)
            self.update_title()
        if self.recorder is None or recorder.frame_count != frames:
            glfw.make_context_current(self.window)

    # ----------------------------------------------------------------- input

    def key(self, window, key, scancode, action, mods):
        if self.mode == "menu":
            self.menu_key(window, key, action)
            return
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_SPACE:
            self.toggle()
        elif key == glfw.KEY_N:
            self.request_reset(True)
        elif key == glfw.KEY_R:
            self.request_reset()
        elif key == glfw.KEY_X:
            if self.run.status == "running":
                self.adapter.cancel_requested = True
                self.paused = False
        elif key == glfw.KEY_C:
            # Presets 0-2 are fixed views; 3 is the director, which follows the action.
            self.camera_preset = (self.camera_preset + 1) % 4
            self.director = None
            if self.camera_preset == 3:
                self.director = CameraDirector(self.adapter, self.speed)
                self.director.update(self.camera, 0.0)
            else:
                self.camera = make_camera(self.camera_preset, self.adapter.manifest.id)
        elif key in (glfw.KEY_EQUAL, glfw.KEY_KP_ADD):
            self.speed = min(4.0, self.speed * 2)
            self.reanchor()
        elif key in (glfw.KEY_MINUS, glfw.KEY_KP_SUBTRACT):
            self.speed = max(0.25, self.speed / 2)
            self.reanchor()
        elif key == glfw.KEY_S:
            self.snapshot_requested = True
        elif key == glfw.KEY_V:
            self.toggle_recording()
        elif key == glfw.KEY_M:
            self.request_menu()
        elif key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)

    def menu_key(self, window, key, action):
        if action not in (glfw.PRESS, glfw.REPEAT):
            return
        if key == glfw.KEY_UP:
            self.menu.move(-1)
            self.set_notice("")
        elif key == glfw.KEY_DOWN:
            self.menu.move(1)
            self.set_notice("")
        elif action == glfw.PRESS and key in (glfw.KEY_ENTER, glfw.KEY_KP_ENTER):
            self.launch_requested = True
        elif action == glfw.PRESS and key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)

    def menu_click(self, x: float, y: float, width: int, height: int):
        """Click a card to select it; click the selected card to start it."""
        cards = menu_layout(width, height, len(self.menu.entries))
        for index, (x0, y0, x1, y1) in enumerate(cards):
            if x0 <= x <= x1 and y0 <= y <= y1:
                if index == self.menu.index:
                    self.launch_requested = True
                else:
                    self.menu.select(index)
                    self.set_notice("")
                return

    def scroll(self, window, xoffset, yoffset):
        if self.mode != "scene":
            return
        self.director = None  # manual zoom takes the camera back
        self.camera.distance = np.clip(self.camera.distance * (1 - 0.08 * yoffset), 0.6, 3.5)

    def mouse_button(self, window, button, action, mods):
        if button != glfw.MOUSE_BUTTON_LEFT:
            return
        x, y = glfw.get_cursor_pos(window)
        width, height = glfw.get_window_size(window)
        if self.mode == "menu":
            if action == glfw.PRESS:
                self.menu_click(x, y, width, height)
            return
        side = 356
        if action == glfw.PRESS and x >= width - side:
            if height - 166 <= y <= height - 121:
                self.toggle()
            elif height - 111 <= y <= height - 68:
                self.request_reset(True)
            return
        self.dragging = action == glfw.PRESS
        self.last_mouse = (x, y)

    def mouse_move(self, window, x, y):
        if self.dragging and self.mode == "scene":
            self.director = None  # manual orbit takes the camera back
            self.camera.azimuth -= (x - self.last_mouse[0]) * 0.30
            self.camera.elevation = np.clip(
                self.camera.elevation - (y - self.last_mouse[1]) * 0.25, -89, -5
            )
        self.last_mouse = (x, y)

    # --------------------------------------------------------------- drawing

    def pixels(self, array, x: int, y: int):
        """Draw an RGB image, or a cached HUD panel given as (bottom-up bytes, image)."""
        if isinstance(array, tuple):
            flat, image = array
        else:
            flat, image = np.ascontiguousarray(array[::-1]).ravel(), array
        height, width = image.shape[:2]
        mujoco.mjr_drawPixels(flat, None, mujoco.MjrRect(x, y, width, height), self.context)

    def draw_menu(self):
        width, height = glfw.get_framebuffer_size(self.window)
        logical_width, logical_height = glfw.get_window_size(self.window)
        if min(width, height, logical_width, logical_height) <= 0:  # minimized
            glfw.poll_events()
            return
        key = (width, height, logical_width, self.menu.index, self.menu_notice, self.menu_error)
        if key != self._menu_key:
            image = menu_screen(
                logical_width, logical_height, self.menu, self.menu_notice, self.menu_error
            )
            if (width, height) != (logical_width, logical_height):
                image = np.array(
                    Image.fromarray(image).resize((width, height), Image.Resampling.LANCZOS)
                )
            self._menu_key, self._menu_image = key, image
        # A scene frame leaves its depth buffer behind and drawPixels is depth-tested, so
        # the last 3D frame hid parts of the menu (M looked broken). Drawing a full-window
        # mjr_rectangle first lets the menu draw in full, verified by pixel readback.
        mujoco.mjr_rectangle(mujoco.MjrRect(0, 0, width, height), 0, 0, 0, 1)
        self.pixels(self._menu_image, 0, 0)
        glfw.swap_buffers(self.window)
        glfw.poll_events()

    def draw(self, force: bool = False):
        frame_start = time.perf_counter()
        if not force and frame_start < self.next_frame:
            glfw.poll_events()
            return
        width, height = glfw.get_framebuffer_size(self.window)
        # UI is drawn in framebuffer pixels; mouse coordinates are scaled separately below.
        logical_width, logical_height = glfw.get_window_size(self.window)
        if min(width, height, logical_width, logical_height) <= 0:
            glfw.poll_events()
            return
        scale = width / max(logical_width, 1)
        side = round(356 * scale)
        top = round(96 * scale)
        bottom = round(44 * scale)
        viewport = mujoco.MjrRect(0, bottom, width - side, max(1, height - top - bottom))
        if self.director is not None:
            elapsed = frame_start - self.last_frame if self.last_frame else 0.0
            self.director.update(self.camera, min(max(elapsed, 0.0), 0.1))
        mujoco.mjv_updateScene(
            self.adapter.model,
            self.adapter.data,
            self.options,
            None,
            self.camera,
            mujoco.mjtCatBit.mjCAT_ALL,
            self.scene,
        )
        mujoco.mjr_render(viewport, self.scene, self.context)
        logical_height = round(height / scale)

        def cached(name, key, size, build):
            previous = self._hud_images.get(name)
            if previous is None or previous[0] != key:
                array = build()
                if (array.shape[1], array.shape[0]) != size:
                    array = np.array(Image.fromarray(array).resize(size, Image.Resampling.LANCZOS))
                # Keep the bottom-up contiguous bytes mjr_drawPixels wants, so unchanged
                # panels are not flipped and copied again on every frame.
                self._hud_images[name] = key, (np.ascontiguousarray(array[::-1]).ravel(), array)
            return self._hud_images[name][1]

        header_key = (width, height, logical_width, self.adapter.seed)
        sidebar_key = (
            width,
            height,
            logical_width,
            id(self.run),
            self.run.status,
            self.run.error,
            self.paused,
            self.speed,
            self.adapter.phase,
        )
        simulation_time = float(self.adapter.data.time)
        if (
            sidebar_key != self._sidebar_key
            or self.snapshot_requested
            or (
                simulation_time != self._sidebar_sim_time
                and frame_start - self._sidebar_time >= HUD_SECONDS
            )
        ):
            self._hud_images.pop("sidebar", None)
            self._sidebar_key = sidebar_key
            self._sidebar_time = frame_start
            self._sidebar_sim_time = simulation_time

        self.pixels(
            cached(
                "header",
                header_key,
                (width - side, top),
                lambda: header(round((width - side) / scale), self.adapter.seed),
            ),
            0,
            height - top,
        )
        self.pixels(
            cached(
                "sidebar",
                sidebar_key,
                (side, height),
                lambda: sidebar(356, logical_height, self.run, self.paused, self.speed),
            ),
            width - side,
            0,
        )
        self.pixels(
            cached(
                "footer",
                header_key,
                (width - side, bottom),
                lambda: footer(round((width - side) / scale)),
            ),
            0,
            0,
        )
        if self.snapshot_requested:
            rgb = np.empty((height, width, 3), dtype=np.uint8)
            mujoco.mjr_readPixels(rgb, None, mujoco.MjrRect(0, 0, width, height), self.context)
            path = (
                self.report_path.parent / f"snapshot-seed-{self.adapter.seed}-{self.run.status}.png"
            )
            path.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(rgb[::-1]).save(path)
            print(f"Snapshot: {path}", flush=True)
            self.snapshot_requested = False
        glfw.swap_buffers(self.window)
        glfw.poll_events()
        self.last_frame = frame_start
        # Advance an absolute deadline, instead of sleeping a full interval after the
        # frame's CPU/GPU cost. Skip missed deadlines without a burst of catch-up frames.
        # A forced early frame leaves the schedule alone; advancing it pushed the deadline
        # a whole frame ahead per forced draw (145 forced draws stalled pacing ~2 s).
        if frame_start >= self.next_frame:
            interval = self.frame_interval()
            missed = int((frame_start - self.next_frame) / interval) + 1
            self.next_frame += missed * interval

    def frame_interval(self) -> float:
        """60 fps, or 30 fps while physics trails the chosen speed so drawing yields to it."""
        return FRAME_SECONDS * 2 if self.behind else FRAME_SECONDS

    def wait_for_frame(self):
        """Wake for either input or the next presentation deadline."""
        remaining = self.next_frame - time.perf_counter()
        if remaining > 0:
            glfw.wait_events_timeout(min(remaining, FRAME_SECONDS))

    def on_step(self):
        if self.recorder is not None:
            self.capture_frame()
        self.draw()
        while (
            self.paused
            and not self.adapter.cancel_requested
            and not glfw.window_should_close(self.window)
        ):
            self.draw()
            self.wait_for_frame()
        if glfw.window_should_close(self.window):
            self.adapter.cancel_requested = True
            raise Cancelled("Viewer closed by the operator.")
        target = self.anchor_wall + (self.adapter.data.time - self.anchor_sim) / self.speed
        remaining = target - time.perf_counter()
        if remaining > 0:
            self.behind = False
            time.sleep(min(remaining, 0.02))
        else:
            self.behind = self.behind or remaining < -FRAME_SECONDS
            if remaining < -MAX_LAG_SECONDS:
                # Drop the debt instead of fast-forwarding once physics catches up, so the
                # motion keeps a steady on-screen speed rather than bursting.
                self.reanchor()

    def show(self, auto_start: bool = False):
        self.start_requested = auto_start and self.mode == "scene"
        self.next_action = None
        try:
            while not glfw.window_should_close(self.window):
                if self.mode == "menu":
                    if self.launch_requested:
                        self.launch_requested = False
                        entry = self.menu.selected
                        if entry.kind == "booth":
                            # The booth owns its own window; hand off and return to the menu.
                            self.next_action = "booth"
                            glfw.set_window_should_close(self.window, True)
                            continue
                        self.launch(entry)
                        continue
                    self.draw_menu()
                    glfw.wait_events_timeout(0.05)
                    continue
                if self.menu_requested:
                    self.enter_menu()
                    continue
                if self.reset_seed is not None:
                    self.adapter.reset(self.reset_seed)
                    self.reset_seed = None
                    self.run = Run(self.adapter)
                    self.paused = False
                if self.start_requested:
                    self.start_requested = False
                    if self.record_armed:
                        self.start_recording()
                    self.reanchor()
                    try:
                        self.run.execute(
                            lambda receipt: print(
                                f"{receipt.simulation_time:6.1f}s  {receipt.action:5}  "
                                f"{receipt.subject}  verified",
                                flush=True,
                            )
                        )
                    finally:
                        self.stop_recording()
                    self.run.save(self.report_path)
                    print(f"{self.run.status.upper()}: {self.report_path}", flush=True)
                self.draw()
                self.wait_for_frame()
        finally:
            self.close()
        return self.next_action

    def close(self):
        self.stop_recording()
        if self.adapter is not None:
            self.adapter.on_step = None
        if self.context is not None:
            self.context.free()
            self.context = None
        glfw.destroy_window(self.window)
        glfw.terminate()
