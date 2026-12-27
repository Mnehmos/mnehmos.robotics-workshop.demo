"""Run bookkeeping and replayable evidence, shared by the viewer and headless CLI."""

import json
import platform
import shutil
import time
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

import mujoco

from workshop import __version__
from workshop.planning import CleanupPlanner
from workshop.planning.cooperative import CooperativePlanner
from workshop.robotics.adapter import Cancelled, MujocoAdapter
from workshop.robotics.awareness import SafetyEvent
from workshop.robotics.scene import ROOT
from workshop.skills.api import Receipt, Workshop


def simultaneity(intervals: dict[str, list[list[float]]]) -> float | None:
    """Share of motion time during which two arms were moving at once (None for one arm)."""
    if len(intervals) < 2:
        return None
    events: list[tuple[float, int]] = []
    for spans in intervals.values():
        for start, end in spans:
            events.append((start, 1))
            events.append((end, -1))
    events.sort(key=lambda event: (event[0], event[1]))
    union = overlap = 0.0
    moving = 0
    previous = None
    for moment, change in events:
        if previous is not None:
            if moving >= 1:
                union += moment - previous
            if moving >= 2:
                overlap += moment - previous
        moving += change
        previous = moment
    return round(overlap / union, 3) if union > 0 else 0.0


class Run:
    def __init__(self, adapter: MujocoAdapter, *, serial: bool = False):
        self.adapter = adapter
        self.workshop = Workshop(adapter)
        self.multi_arm = len(adapter.manifest.arms) > 1
        self.serial = serial and self.multi_arm
        self.initial = adapter.observe(commit=False).to_dict()
        self.status = "ready"
        self.error: str | None = None
        self.elapsed = 0.0
        self.events: list[dict] = []
        self.handoffs: list[dict] = []

    @property
    def mode(self) -> str:
        if not self.multi_arm:
            return "blocking"
        return "serial" if self.serial else "simultaneous"

    def simultaneity_ratio(self) -> float | None:
        return simultaneity(self.adapter.motion_intervals()) if self.multi_arm else None

    def execute(self, on_action=None) -> bool:
        start = time.perf_counter()
        self.status = "running"

        def record(receipt: Receipt):
            # With two arms, a receipt arrives while the other arm may be mid-grasp: the
            # snapshot must not commit anyone's grasp bookkeeping.
            state = self.adapter.observe(commit=False) if self.multi_arm else self.adapter.observe()
            self.events.append({**asdict(receipt), "state": state.to_dict()})
            if on_action:
                on_action(receipt)

        try:
            if self.multi_arm:
                planner = CooperativePlanner(self.workshop, serial=self.serial)
                self.handoffs = planner.handoffs
                while True:
                    try:
                        success = planner.run(record)
                        self.adapter.phase = "Final settling check"
                        self.adapter.settle(1.0)
                        break
                    except SafetyEvent as exc:
                        self.adapter.recover(exc.incident)
            else:
                success = CleanupPlanner(self.workshop).run(record)
                self.adapter.phase = "Final settling check"
                self.adapter.settle(1.0)
            if not success or not self.workshop.verify_complete():
                raise RuntimeError("The final world state did not pass physical verification.")
            self.status = "complete"
            self.adapter.phase = f"All {len(self.adapter.manifest.tools)} tools verified"
            return True
        except Cancelled as exc:
            self.status = "cancelled"
            self.error = str(exc)
            self.adapter.phase = "Cancelled - reset to restart"
            return False
        except Exception as exc:
            self.status = "failed"
            self.error = str(exc)
            self.adapter.phase = "Stopped - physical verification failed"
            return False
        finally:
            self.elapsed = time.perf_counter() - start
            if self.adapter.awareness:
                self.adapter.awareness.finish(
                    "complete" if self.status == "complete" else "stopped"
                )
            if self.status != "complete":
                self.adapter.hold_position()

    def report(self) -> dict:
        intervals = self.adapter.motion_intervals()
        return {
            "schema_version": 4 if self.adapter.awareness else 3,
            **(self.adapter.awareness.report() if self.adapter.awareness else {}),
            "scene": self.adapter.manifest.id,
            "scatter_profile": self.adapter.profile_name,
            "execution_mode": self.mode,
            "controller": self.adapter.controller,
            "ik_fallbacks": self.adapter.ik_fallbacks,
            "demo_version": __version__,
            "mujoco_version": mujoco.__version__,
            "python_version": platform.python_version(),
            "robot_revision": json.loads(
                (ROOT / "sim/robots/panda/provenance.json").read_text(encoding="utf-8")
            )["revision"],
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "seed": self.adapter.seed,
            "status": self.status,
            "success": self.status == "complete" and self.workshop.verify_complete(),
            "error": self.error,
            "wall_seconds": round(self.elapsed, 3),
            "initial_state": self.initial,
            "final_state": self.adapter.observe(commit=False).to_dict(),
            "final_physics": {
                "qpos": self.adapter.data.qpos.tolist(),
                "qvel": self.adapter.data.qvel.tolist(),
                "ctrl": self.adapter.data.ctrl.tolist(),
            },
            "grasp_evidence": self.adapter.grasp_evidence,
            "collision_checked_segments": self.adapter.checked_segments,
            "actions": self.events,
            "arm_states_final": self.adapter.arm_states(),
            "motion_intervals": {
                arm_id: [[round(start, 3), round(end, 3)] for start, end in spans]
                for arm_id, spans in intervals.items()
            },
            "simultaneity": simultaneity(intervals) if self.multi_arm else None,
            "handoffs": self.handoffs,
            "replay": (
                f"python scripts/run_demo.py --headless --scene {self.adapter.manifest.id} "
                f"--seed {self.adapter.seed}"
                + (
                    f" --controller {self.adapter.controller}"
                    if self.adapter.controller != "baseline"
                    else ""
                )
                + (" --clutter" if self.adapter.profile_name == "clutter" else "")
                + (" --serial" if self.serial else "")
            ),
        }

    def save(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists():
            history = path.parent / "history"
            history.mkdir(exist_ok=True)
            timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
            shutil.copy2(path, history / f"{path.stem}-{timestamp}.json")
        temporary = path.with_suffix(path.suffix + ".tmp")
        temporary.write_text(
            json.dumps(self.report(), indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        temporary.replace(path)
