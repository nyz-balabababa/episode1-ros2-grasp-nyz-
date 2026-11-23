"""Behavioral scenarios exercised identically against Python and production C++ scheduler."""
import json
import subprocess
from pathlib import Path
import numpy as np
import pytest
from episode_vla.progress import ChunkBuffer

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="session")
def cpp_probe(tmp_path_factory):
    binary = tmp_path_factory.mktemp("progress_cpp") / "probe"
    subprocess.run(["g++", "-std=c++17", "-O0", "-I", str(ROOT / "src"),
                    "-I", str(ROOT.parent / "episode_driver/third_party"),
                    str(ROOT / "tests/progress_probe.cpp"), "-o", str(binary)], check=True)
    return binary


def python_run(events):
    p, results = ChunkBuffer(), []
    for e in events:
        out = {}
        if e["op"] == "mode":
            p.feedback_prefix_match = bool(e.get("feedback_prefix_match",False))
            p.serial_grip_join = bool(e.get("serial_grip_join",False))
        elif e["op"] == "observe":
            p.observe(e["measured"], e["commanded"])
        elif e["op"] == "replace":
            out["admission"] = p.replace(np.array(e["actions"]), e["captured"], 1, e["now"],
                np.array(e["origin"]), np.array(e["request_command"]), e["revision"])
        elif e["op"] == "sample":
            a = p.sample(e["now"])
            out["action"] = None if a is None else a.tolist()
        elif e["op"] == "reset":
            p.reset()
        out.update(revision=p.revision, phase=p.phase, replan=p.replan, slowed=p.slowed,
                   tracking_error=p.tracking_error, limit_gap=p.limit_gap)
        results.append(out)
    return results


def run(events, cpp_probe):
    py = python_run(events)
    cpp = json.loads(subprocess.run([str(cpp_probe)], input=json.dumps(events), text=True,
                                   capture_output=True, check=True).stdout)
    assert len(py) == len(cpp)
    for a, b in zip(py, cpp):
        assert a.keys() == b.keys()
        for k in a:
            if isinstance(a[k], (list, float)):
                np.testing.assert_allclose(a[k], b[k], atol=1e-10)
            else:
                assert a[k] == b[k], (k, a, b)
    return py


def q(x=0., grip=1.):
    return [x, 0., 0., 0., 0., 0., grip]


def observe(actual=0., command=None, grip=1., measured_grip=None):
    return dict(op="observe", measured=q(actual, grip if measured_grip is None else measured_grip),
                commanded=q(actual if command is None else command, grip))


def replace(actions, now=.3, origin=None, command=None, revision=0):
    return dict(op="replace", actions=actions, captured=0., now=now,
                origin=q() if origin is None else origin,
                request_command=q() if command is None else command, revision=revision)


def sample(now):
    return dict(op="sample", now=now)


def test_delayed_inference_does_not_invent_motion(cpp_probe):
    rows=[q(i*.01) for i in range(50)]
    result=run([observe(),replace(rows),sample(.3)],cpp_probe)
    assert result[-1]["action"] == rows[0]
    assert result[-1]["phase"] == 0


def test_moving_robot_uses_local_time_hint(cpp_probe):
    rows=[q(i*.01) for i in range(50)]
    result=run([observe(.06),observe(.08),replace(rows),sample(.3)],cpp_probe)
    assert result[-1]["action"][0] == pytest.approx(.09)


def test_rate_limiter_lag_stops_phase_then_catches_up(cpp_probe):
    rows=[q(.10+i*.01) for i in range(50)]
    result=run([observe(),replace(rows,now=0),sample(0),observe(.01,.02),sample(.04),
                observe(.09,.10),sample(.08)],cpp_probe)
    assert result[4]["phase"] == 0
    assert result[4]["slowed"]
    assert result[-1]["phase"] > 0


def test_tracking_lag_slows_and_severe_lag_replans(cpp_probe):
    rows=[q(.14)]*50
    result=run([observe(0,.14),replace(rows,now=0,command=q(.14)),sample(0),
                sample(.4),sample(.8)],cpp_probe)
    assert result[3]["phase"] == 0
    assert result[-1]["action"] is None and result[-1]["replan"]


def test_small_tracking_error_slows_without_waiting_for_exact_arrival(cpp_probe):
    rows=[q(.06)]*50
    result=run([observe(0,.06),replace(rows,now=0,command=q(.06)),sample(0),sample(.04)],cpp_probe)
    assert 0 < result[-1]["phase"] < 1


def test_gripper_contact_does_not_require_measured_full_closure(cpp_probe):
    rows=[q(0,0)]*50
    result=run([observe(grip=0,measured_grip=.4),replace(rows,now=0,origin=q(0,.4),command=q(0,0)),
                sample(0),sample(.04)],cpp_probe)
    assert result[-1]["phase"] == 1
    assert not result[-1]["slowed"]


def test_phase_change_during_inference_rejects_same_arm_pose(cpp_probe):
    rows=[q(.01)]*50
    result=run([observe(),observe(grip=0),replace(rows)],cpp_probe)
    assert result[-1]["admission"] == "rejected"


def test_close_and_reopen_history_is_not_erased(cpp_probe):
    result=run([observe(),observe(grip=0),observe(grip=1),replace([q()]*50)],cpp_probe)
    assert result[-1]["revision"] == 2
    assert result[-1]["admission"] == "rejected"


def test_no_skipping_unexecuted_gripper_transition(cpp_probe):
    rows=[q(i*.01, 1 if i<3 else 0) for i in range(50)]
    result=run([observe(.06),observe(.08),replace(rows)],cpp_probe)
    assert result[-1]["admission"] == "rejected"


def test_opposite_motion_is_not_selected_by_position_alone(cpp_probe):
    result=run([observe(.04),observe(.05),replace([q(.03)]*50)],cpp_probe)
    assert result[-1]["admission"] == "rejected"


def test_scheduler_cannot_jump_many_actions_after_timer_delay(cpp_probe):
    rows=[q()]*50
    result=run([observe(),replace(rows,now=0),sample(0),sample(.4)],cpp_probe)
    assert result[-1]["phase"] == 1


def test_old_observation_is_still_rejected_even_when_robot_held(cpp_probe):
    result=run([observe(),replace([q()]*10,now=.5)],cpp_probe)
    assert result[-1]["admission"] == "expired"


def test_playback_has_absolute_age_bound(cpp_probe):
    result=run([observe(),replace([q()]*50,now=0),sample(0),sample(2.2)],cpp_probe)
    assert result[-1]["action"] is None and result[-1]["replan"]


def test_large_join_is_rejected(cpp_probe):
    result=run([observe(),replace([q(.4)]*50)],cpp_probe)
    assert result[-1]["admission"] == "rejected"


def prefix_mode():
    return dict(op="mode", feedback_prefix_match=True)


def test_prefix_match_recovers_valid_prefix_without_skipping_grip(cpp_probe):
    rows=[q(i*.01, 1 if i<4 else .7) for i in range(50)]
    events=[observe(.02),observe(.03),replace(rows,now=.4)]
    legacy=run(events,cpp_probe)
    assert legacy[-1]["admission"] == "rejected"
    result=run([prefix_mode()]+events+[sample(.4)],cpp_probe)
    assert result[-2]["admission"] == "accepted"
    assert result[-1]["action"] == rows[3]


def test_prefix_match_prioritizes_actual_pose_over_elapsed_time(cpp_probe):
    rows=[q(.03)]+[q(.05)]*49
    result=run([prefix_mode(),observe(.02),observe(.03),
                replace(rows,now=.4),sample(.4)],cpp_probe)
    assert result[-1]["action"] == rows[0]


@pytest.mark.parametrize("events",[
    [observe(),observe(grip=0),replace([q(.01)]*50)],
    [observe(.04),observe(.05),replace([q(.03)]*50)],
    [observe(),replace([q(.4)]*50)],
    [observe(),replace([q(.08,0)]*50)],
    [observe(),replace([q()]*10,now=.5)],
])
def test_prefix_match_keeps_phase_direction_joint_and_age_guards(cpp_probe,events):
    result=run([prefix_mode()]+events,cpp_probe)
    assert result[-1]["admission"] in ("rejected","expired")


def test_prefix_match_survives_task_reset(cpp_probe):
    rows=[q(i*.01,1 if i<4 else .7) for i in range(50)]
    result=run([prefix_mode(),dict(op="reset"),observe(.02),observe(.03),
                replace(rows,now=.4),sample(.4)],cpp_probe)
    assert result[-1]["action"] == rows[3]


def serial_mode():
    return dict(op="mode", feedback_prefix_match=True, serial_grip_join=True)


def test_serial_join_aligns_arm_before_closing(cpp_probe):
    rows=[q(.06,0)]*50
    events=[observe(),replace(rows,now=0)]
    assert run([prefix_mode()]+events,cpp_probe)[-1]["admission"] == "rejected"
    r=run([serial_mode()]+events+[sample(0),observe(.03,.06),sample(.05)],cpp_probe)
    assert r[3]["action"] == q(.06,1)
    assert r[-1]["action"] == rows[0]


def test_serial_join_does_not_bridge_large_moves_or_opening(cpp_probe):
    for rows in [[q(.09,0)]*50,[q(.06,1)]*50]:
        grip=1 if rows[0][6]==0 else 0
        result=run([serial_mode(),observe(grip=grip),
                    replace(rows,now=0,command=q(0,grip))],cpp_probe)
        assert result[-1]["admission"] == "rejected"


def test_serial_join_still_times_out_when_arm_does_not_follow(cpp_probe):
    r=run([serial_mode(),observe(),replace([q(.06,0)]*50,now=0),
           sample(0),sample(.51)],cpp_probe)
    assert r[3]["action"][6] == 1
    assert r[-1]["action"] is None and r[-1]["replan"]


def test_serial_join_keeps_gripper_revision_guard(cpp_probe):
    r=run([serial_mode(),observe(),observe(grip=0),
           replace([q(.06,0)]*50,now=.2)],cpp_probe)
    assert r[-1]["admission"] == "rejected"
