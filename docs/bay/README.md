# Four-beam roof placement

[Watch seed 0](Roof.mp4) · [Review three runs](results.json) · [Loose hardware experiment](../joint/)

The PR 2 machine loads four W8x10 members from a transverse transfer rack in one
MuJoCo world. Each starts as a separate free body on two stands. The robot attaches
four clamps, moves the rack to centre each beam, and sets the members from ridge
to eave. It checks the previously placed beams after each return, stows the clamps
and verifies the complete set after settling. Seeds 0, 4 and 7 passed. The film is
an accelerated replay of measured poses, with camera cuts.

Staging the other members directly ahead of the forklift stopped the balance check
at a negative margin. A moving rack cleared the travel path. During the first index
the next member hit a lowered clamp. The machine now retains 0.60 m of lift for that move.

The two supporting frames are already standing. Working-side seats and main frame
volumes have contact geometry. The far slope and flange trim are visual context.
The four installed beams rest on their seats under gravity. Fastening is a separate
bench experiment. This is a placement test using the assumptions in
[ADR 008](../decisions/008-dual-body-tool-belt.md). The drive guide, rigid boom,
assumed arm strengths, simulated pose measurements and computed tipping check
do not validate real equipment.

The delivery, storage and framing sections of the
[Mueller prefabricated building manual](https://mueller-qa.muellerinc.com/documents/20143/5571109/14007%2BPrefab%2BInstall%2BManual%2Bv5.pdf/abea467a-4d27-ee7b-85c2-330a455cd57c?t=1677789412012#page=24)
informed the staging concept. This model omits erection bracing, connections and field procedures.

Run `uv run python scripts/run_dual_body.py --bay --headless --seeds 0 4 7`.
