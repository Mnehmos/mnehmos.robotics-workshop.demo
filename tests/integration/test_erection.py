import mujoco
import pytest

from workshop.robotics.erection import IN, build_erection
from workshop.robotics.erection_control import ErectionError, Erector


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
