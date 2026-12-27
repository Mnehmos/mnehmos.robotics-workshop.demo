# Recovering a missed bolt pickup on the reach forklift

[Watch seed 0](Retry.mp4) · [Trial records](results.json)

```sh
uv run python scripts/run_dual_body.py --erect
uv run python scripts/run_dual_body.py --erect --miss-first --headless --seeds 0 1
uv run --extra video python scripts/run_dual_body.py --erect --miss-first --record artifacts/retry.mp4
```

The existing four arms lift the 4.83 m member and adjust its yaw and position over the eave. The two inner hands keep their clamps closed while the outer wrists open theirs. Each outer tool carries opposing fingers with rotating pads. Each fixed bin contains a loose square-head bolt on its side and a loose square nut. There are no tray motors, bolt guides, grasp welds or simulated thread forces in this job.

## Recovery

The optional fault disables one hand's first pinch. The controller checks contact on both sides of the head and measures the height above the bin floor. An empty lift stays in the record as a failure. The other arm can keep its part while the affected hand opens, reads the current bolt position, approaches again and tries another pickup. The controller allows three tries per pickup and three insertion attempts. During insertion it checks shank depth before releasing, then checks head contact, tip position and support at both ends again after withdrawal.

No part poses are overwritten during the job. The collision planner projects a gripped bolt into its scratch copy. Contact forces determine what the live bolt does. The video compresses time and changes viewpoints during replay of a single trial.

## Scope

This is a programmed controller with direct access to simulation poses. It assumes a reachable bolt lying in the bin with its axis approximately along the pickup direction. Its finger pads roll the bolt down from that orientation. It does not handle arbitrary piles, parts lost outside the bin or a midair loss of grasp. Collision and reach failures are reported. A missed grip that recovers stays visible in the receipts.

The two inserted bolts remain loose. Both nuts stay in the bins. Thread starting, counterholding, torque control and screw driving remain open. The legacy [guided experiment](../erection/README.md) is available separately through `--guided`.
