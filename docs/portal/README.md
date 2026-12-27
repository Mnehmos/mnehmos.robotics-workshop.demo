# E40  /  Metal building portal

[Watch the sequence](E40.mp4) · [Inspect the mounting patterns](Patterns.pdf) · [Review the fit ledger](fit.json)

![Drilling, flange pass, fit-up and pitched mount](E40.gif)

Open [E40.step](E40.step) or [E40.FCStd](E40.FCStd) for a single 164-solid portal.
Open [Cleat.step](Cleat.step) for a cropped 79-solid left knee including the detachable bracket.
The bracket is an option shown separately. CAD interchange uses millimetres. The ledger
and design inputs use inches.

![End plate and column](Eave.jpg)
![Mating cleat](Cleat.jpg)

## Reading the geometry

The column gridlines are 40 ft apart. The 16 ft datum is the top steel line projected
to the inside face of the column. Clear height is lower. The tapered web deepens toward
the column over 66 in of horizontal run. The vertical end plate mates to the column,
while the gold seat follows the 2 in 12 roof. Four 3/4 in nominal shanks join the seat
to a removable fin cleat. Its two open 13/16 in holes are 7 in apart and centered 4 in
above the sole's upper face in local coordinates. The receiving member is omitted.

In the ledger, K and F mark opposite knees and P marks the apex. Each index starts
at zero and advances from the lowest row, negative transverse coordinate first.
The inclined seat coordinates reference the lower face in horizontal projection.
Use the true face on sheet 2 for comparison. The enlarged tool conflicts are on
the second and sixth knee rows at both eaves, plus both ends of the top apex pair.

The generator checks solid validity, positive interference above 0.001 cubic mm,
pin fit, and straight cylindrical tool volumes starting at washer faces. Separate
main bolt groups are excluded from mutual overlap checks. The compact 2.25 in
diameter by 5 in cylinder clears both ends at all 32 main bolt locations. A 3.5 in
diameter by 8 in probe hits steel in 12 of 64 approaches. The cleat has separate
compact probe checks for its four fasteners. STEP exports are reimported and checked.

## Scope

These example sizes have no load rating. Geometry alone cannot establish connection
strength, code compliance, weld requirements, bracing, anchor design or erection safety.
No fabrication release. The video uses scripted motions and nominal rigid hardware.
It omits threads, weld buildup, tooling bodies beyond the probe, distortion, tolerances
and installation forces. The five frames at 15 ft spacing, roof members and slab
illustrate scale. Only one primary frame was checked. The shop sequence is independent
of the workshop's MuJoCo tasks and learned controller.

Background on portal geometry and connection types appears in
[SCI P399](https://steelconstruction.info/upload/Wiki-Files/4/45/SCI_P399.pdf).
All dimensions here are study choices.

## Rebuild

Run from the repository root with system FreeCAD Python bindings and ReportLab,
the workshop video dependencies, DejaVu Sans, Embree 4, g++, OpenMP and FFmpeg.
Use a fresh private temporary directory.

```sh
tmp=$(mktemp -d)
PYTHONPATH=/usr/lib/freecad/lib /usr/bin/python3 scripts/portal_cad.py docs/portal "$tmp"
g++ -shared -fPIC -O3 -ffast-math -fopenmp scripts/portal/shader.cpp -l:libembree4.so.4 -o "$tmp/shader.so"
for mode in still movie detail
do
    python scripts/portal/preview.py "$tmp" "$mode"
done
sh scripts/portal/finish.sh "$tmp"
/usr/bin/python3 scripts/portal/sheet.py
```

The renderer assumes the E40 dimensions and shot durations. Recheck framing,
fixture coordinates and sheet labels after changing geometry.
