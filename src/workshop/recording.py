"""Export actual simulation frames, with the same status panel as the interactive demo."""

from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from workshop.camera import CameraDirector
from workshop.display import footer, header, make_camera, sidebar, visual_options


def video_extras_missing() -> str | None:
    """Name the missing video dependency, or None when MP4 export is available."""
    try:
        import imageio.v2  # noqa: F401
        import imageio_ffmpeg  # noqa: F401
    except ImportError as exc:
        return f"Recording needs the video extra ({exc.name or exc}): uv sync --extra video"
    return None


def recording_path(directory: Path, scene_id: str, seed: int) -> Path:
    """record-SEED.mp4 (scene 001) or record-SCENE-SEED.mp4; later takes never overwrite."""
    stem = f"record-{seed}" if scene_id == "001" else f"record-{scene_id}-{seed}"
    path = directory / f"{stem}.mp4"
    take = 2
    while path.exists():
        path = directory / f"{stem}-take{take}.mp4"
        take += 1
    return path


class Recorder:
    def __init__(self, run, path: Path, speed: float = 2.0, fps: int = 24, director: bool = True):
        import imageio.v2 as imageio

        self.run = run
        self.path = path
        self.speed = speed
        self.fps = fps
        self.next_frame = float(run.adapter.data.time)
        self.frame_count = 0
        self.renderer = mujoco.Renderer(run.adapter.model, height=820, width=1084)
        self.camera = make_camera(0, run.adapter.manifest.id)
        # The director follows the action; fixed keeps the establishing view throughout.
        self.director = CameraDirector(run.adapter, speed) if director else None
        if self.director is not None:
            self.director.update(self.camera, 0.0)
        self.options = visual_options()
        self.writer = imageio.get_writer(
            path,
            fps=fps,
            codec="libx264",
            quality=8,
            macro_block_size=None,
            ffmpeg_log_level="error",
        )

    def frame(self) -> np.ndarray:
        self.renderer.update_scene(
            self.run.adapter.data, camera=self.camera, scene_option=self.options
        )
        scene = self.renderer.render()
        image = np.zeros((960, 1440, 3), dtype=np.uint8)
        image[96:916, :1084] = scene
        image[:96, :1084] = header(1084, self.run.adapter.seed)
        image[916:, :1084] = footer(1084)
        image[:, 1084:] = sidebar(356, 960, self.run, False, self.speed)
        return image

    def capture(self, force: bool = False):
        if force or self.run.adapter.data.time >= self.next_frame:
            if self.director is not None:
                self.director.update(self.camera, 1.0 / self.fps)  # one video frame
            self.writer.append_data(self.frame())
            self.frame_count += 1
            self.next_frame += self.speed / self.fps

    def still(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(self.frame()).save(path)

    def finish(self):
        try:
            final = None if self.director is not None else self.frame()
            for _ in range(self.fps * 2):
                if self.director is not None:  # the closing hold eases into the wide shot
                    self.director.update(self.camera, 1.0 / self.fps)
                self.writer.append_data(self.frame() if final is None else final)
        finally:
            self.writer.close()
            self.renderer.close()

    def abandon(self):
        """Release the writer and GL resources without appending the closing hold."""
        try:
            self.writer.close()
        finally:
            self.renderer.close()
