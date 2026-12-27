# Legacy guided test · Eave installation on the four-arm reach forklift

[Watch seed 0](Eave.mp4) · [Three runs and motor-off check](results.json)

Run the existing workshop controller with the eave tooling enabled.

```sh
uv run python scripts/run_dual_body.py --guided
uv run python scripts/run_dual_body.py --guided --headless --seeds 0 1 2
uv run --extra video python scripts/run_dual_body.py --guided --record artifacts/eave.mp4
```

The truck approaches two stands. Four wrists take clamps from the belts, grip a 4.83 m member weighing 73 kg with end plates, raise it and drive it to the two portal frames. At 5.14 m both seats must touch the beam before the drivers deploy. The inner clamps steady the beam. Each outer hand uses two powered spindles to slide passive trays across the joint, recenter, then drive the bolts. Each tray carries one free bolt above and one free square nut below. The nut pocket resists rotation. All eight pieces have gravity and contact. No hardware pose is assigned during installation.

For each joint the controller requires tray contact, over 100 mm of travel, powered spindle contact, at least 4.75 relative turns, bolt head against the upper plate and nut against the lower plate. It checks both seats and the hardware again after withdrawal and tool return. The video uses time-compressed samples from the run. Only the cutaway makes tray walls transparent. The standard recorder uses its own cameras.

## Limits

Three seeds vary belt placement and motion planning. The beam starts indexed on the stands in all three. This tests repeatability in one layout. The frames are already standing. The four-member rack job remains available with `--bay` and does not install fasteners. Loose pieces are staged in guides at each seat. Bulk picking, drilling, roof screws, other members and full building erection remain open.

The controller is programmed. It reads simulated poses directly. Simplified round heads use friction drive. A compliant force couple engages near the nut entrance and models 6 mm travel per turn with a low-speed locking approximation. These parameters are illustrative. The model omits resolved thread surfaces, material deformation and calibrated preload. The guide rails and shafts include visual-only geometry. This is a simulation of manipulation, with no structural or hardware validation.

For the negative check, replay the same sequence with `motor=False` in the call to `fasten`. The seed 1 check started from the saved state immediately before deployment. The feed motors still descend. The first checked bolt reached only 0.953 turns and verification stopped the job.
