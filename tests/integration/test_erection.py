import math

import mujoco
import numpy as np
import pytest

from workshop.robotics.erection import BAY, IN, ROD_RADIUS, ROD_YIELD, build_erection, build_rods
from workshop.robotics.erection_control import ROD_TENSION, ErectionError, Erector


def test_only_bolted_joints_are_constraints_and_all_start_open():
    xml, parts, joints = build_erection()
    model = mujoco.MjModel.from_xml_string(xml)
    assert model.neq == sum(len(j.points) for j in joints)
    assert not model.eq_active0.any()
    assert set(model.eq_type.tolist()) == {int(mujoco.mjtEq.mjEQ_CONNECT)}
    # Steel carries its full weight; only the crane's own weight is cancelled.
    for name in parts:
        assert model.body_gravcomp[model.body(name).id] == 0
    assert 600 < model.body_mass[model.body("column_al").id] < 720
    assert 600 < model.body_mass[model.body("rafter_al").id] < 720


def test_joint_points_coincide_when_everything_is_in_place():
    _, parts, joints = build_erection()
    goals = {n: p.goal for n, p in parts.items()}
    for joint in joints:
        if joint.name.startswith("beam") or joint.other is None:
            mine = goals[joint.part] + joint.points[0]
            if joint.other is None:
                other = joint.other_points[0]
            elif joint.other.startswith("column"):
                other = goals[joint.other] + joint.other_points[0]
            else:
                continue  # rafter goals are the assembly stands
            assert abs(mine - other).max() < 0.002


def test_a_misaligned_joint_is_refused():
    run = Erector(0, record_hz=0)
    with pytest.raises(ErectionError, match="holes off"):
        run.bolt("column_al_base")
    assert not run.data.eq_active.any()


def test_column_is_held_by_the_clamp_alone():
    run = Erector(0, record_hz=0)
    part = run.parts["column_al"]
    run.clamp(["column_al"], run.grip_state("column_al", dtilt=part.store[2]))
    run.lift_and_check()
    lifted = run.pose("column_al")[0][2]
    run.hold(1.0)
    assert abs(run.pose("column_al")[0][2] - lifted) < 0.001
    run._watch = lambda: None  # the falling column brushes the open hooks
    run._jaws(force=0.0)
    run.hold(0.3)
    run._jaws(part.width / 2 + 0.055)
    run.hold(0.7)
    assert lifted - run.pose("column_al")[0][2] > 0.05


def test_column_drops_onto_its_anchor_bolts_and_is_bolted():
    run = Erector(0, record_hz=0)
    run.column("column_al")
    assert [r["joint"] for r in run.receipts if "joint" in r] == ["column_al_base"]
    position, matrix = run.pose("column_al")
    assert abs(position - run.parts["column_al"].goal).max() < 1 / 8 * IN
    assert matrix[2, 2] > 0.99999


def test_rods_of_an_x_pass_without_touching():
    rods = build_rods()
    assert len(rods) == 8
    for one, two in zip(rods[::2], rods[1::2]):
        assert one.panel == two.panel
        a, b = ([np.array(r.points[0]), np.array(r.points[1]) + [0, BAY, 0]] for r in (one, two))
        n = np.cross(a[1] - a[0], b[1] - b[0])
        assert abs((b[0] - a[0]) @ n) / np.linalg.norm(n) > 2 * ROD_RADIUS + 0.01


def test_a_rod_pulls_but_never_pushes():
    run = Erector(0, record_hz=0)
    name = "rod_wall_l0"
    t = run.tendon[name]
    length = run.rod_length(name)
    column = run.model.joint("free_column_al").dofadr[0]

    def pull(natural):
        run.model.tendon_lengthspring[t, 1] = natural
        mujoco.mj_forward(run.model, run.data)
        return np.linalg.norm(run.data.qfrc_passive[column : column + 3])

    assert run.rod_tension(name) == 0  # not fitted yet
    assert pull(length + 0.001) == 0
    assert pull(length - 0.001) == pytest.approx(run.rod_tension(name), rel=1e-3)
    assert run.rod_tension(name) == pytest.approx(10482, rel=0.01)


def _stand_left_columns(run, lean=0.0):
    """Start with both left columns in place, the far one leaning along the building."""
    for name, angle in (("column_al", 0.0), ("column_bl", lean)):
        q = run.data.joint(f"free_{name}").qpos
        q[:] = [*run.parts[name].goal, math.cos(angle / 2), math.sin(angle / 2), 0, 0]
    mujoco.mj_forward(run.model, run.data)


def test_a_rod_is_refused_when_its_way_is_blocked():
    run = Erector(0, record_hz=0)
    pair = ["rod_wall_l0", "rod_wall_l1"]
    _stand_left_columns(run)
    assert np.abs(run._check_panel(pair)).max() < 1e-6
    middle = np.mean(run.rod_ends(pair[0]), axis=0)
    run.data.joint("free_beam_l0").qpos[:3] = middle
    mujoco.mj_forward(run.model, run.data)
    with pytest.raises(ErectionError, match="would touch beam_l0"):
        run._check_panel(pair)


def test_rods_are_refused_when_the_panel_is_out_of_square():
    run = Erector(0, record_hz=0)
    _stand_left_columns(run, lean=0.003)
    with pytest.raises(ErectionError, match="left wall is out of square"):
        run._check_panel(["rod_wall_l0", "rod_wall_l1"])


def test_rods_that_shift_the_steel_or_go_slack_are_refused(monkeypatch):
    run = Erector(0, record_hz=0)
    pair = ["rod_wall_l0", "rod_wall_l1"]
    pull = dict.fromkeys(run.rods, ROD_TENSION)
    monkeypatch.setattr(run, "rod_tension", lambda name, data=None: pull[name])
    before = {n: run.pose(n)[0] for n in run.steel}
    run.accept_rods(pair, [0.0, 0.0], before)
    run.check_rods()
    assert [r["rod"] for r in run.receipts] == pair

    shifted = before | {"column_al": before["column_al"] + [0, 0.0012, 0]}
    with pytest.raises(ErectionError, match="left wall moved steel by 1.20 mm"):
        run.accept_rods(pair, [0.0, 0.0], shifted)
    assert len(run.receipts) == 2

    pull["rod_wall_l0"] = 0.9 * ROD_TENSION  # it was tight when it was recorded
    with pytest.raises(ErectionError, match="rod_wall_l0 ended at 4.50 kN"):
        run.check_rods()


@pytest.mark.scenario
def test_whole_bay_stands_and_depends_on_its_bolts():
    run = Erector(0, record_hz=0)
    run.sequence()
    report = run.report()
    assert report["joints_bolted"] == report["joints_total"] == 26
    assert report["min_tipping_margin_m"] > 0.5
    assert report["residual_speed"] < 0.005
    assert report["push_bolted_mm"] < 5
    assert report["push_unbolted_mm"] > 50
    assert report["rods_tight"] == report["rods_total"] == 8
    for rod in (r for r in report["receipts"] if "rod" in r):
        assert rod["tension_kN"] == pytest.approx(5.0, rel=0.05)
        assert rod["steel_moved_mm"] < 1.0
    # With the joints free to pivot, only the rods hold the bay up against a push.
    assert report["sway_braced_mm"] < 10
    assert report["sway_unbraced_mm"] > 200
    assert report["sway_peak_rod_kN"] < ROD_YIELD / 1000


def test_a_tool_resting_on_released_steel_is_not_a_collision():
    run = Erector(0, record_hz=0)
    run.let_go = ["rafter_br"], run.state[:3].copy()
    assert run._leaving("rafter_br") and not run._leaving("rafter_bl")
    run.state = run.state + [0, 0, 0.03, *[0] * (len(run.state) - 3)]
    assert not run._leaving("rafter_br")
