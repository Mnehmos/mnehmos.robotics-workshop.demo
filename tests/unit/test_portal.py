"""Regression checks on the published FreeCAD fit ledger."""

import json
from pathlib import Path

ledger = json.loads((Path(__file__).parents[2] / "docs/portal/fit.json").read_text())


def test_portal():
    assert ledger["solids"] == 164
    assert not ledger["interference"] and not ledger["tool"]
    bolts = ledger["fasteners"]
    assert len(bolts) == len({b["id"] for b in bolts}) == 32
    for group, pattern in (("K", "knee"), ("F", "knee"), ("P", "ridge")):
        assert [[b["y"], b["z"]] for b in bolts if b["id"].startswith(group)] == ledger[pattern]
    assert ledger["seat"] == [[x, y] for x in (-6.5, 5.5) for y in (-3.5, 3.5)]
    assert ledger["slope"] == 1 / 6


def test_oversize_probe():
    knee = {(f"{g}{i:02d}", "nut") for g in "KF" for i in (2, 3, 10, 11)}
    apex = {(bolt, end) for bolt in ("P06", "P07") for end in ("head", "nut")}
    assert len(ledger["oversize"]) == 12
    assert {(b, e) for b, e, *_ in ledger["oversize"]} == knee | apex
