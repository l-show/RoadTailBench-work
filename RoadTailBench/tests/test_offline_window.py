import copy
import pytest

from leaderboard.metrics.evaluator import evaluate_leaderboard
from leaderboard.metrics.offline_window import POLICY, select_window


def config(limits=True):
    result = dict(scenario_id="test", ego_mode="agent_ego", ego_start=dict(x=0., y=0.),
                  ego_end=dict(x=100., y=0.), reference_trajectory=[[0., 0.], [100., 0.]],
                  runtime_summary=dict(status="completed", termination_reason="ego_reached_goal"))
    if limits:
        result["algorithm_run_limits"] = dict(policy="native_algorithm_limits.v1", max_speed_kmh=150., max_reference_distance_m=20.)
    return result


def frame(index, x, y=0., speed=1., collisions=None):
    return dict(frame=index, time=index*.05, ego=dict(id=1, location=[x, y, 0.],
        velocity=[speed, 0., 0.], rotation=[0., 0., 0.], control=dict(throttle=0., brake=0., steer=0.)),
        collisions=collisions or [], actors=[], proximity=dict(raycast_available=False))


def collision(index, kind="vehicle.test"):
    return dict(frame=index, other_actor_id=2, other_actor_type=kind)


def test_first_inclusive_arrival_ignores_later_limits_and_collisions():
    frames = [frame(1, 0.), frame(2, 90.), frame(3, 130., speed=100., collisions=[collision(3)])]
    before = copy.deepcopy(frames)
    selected, audit = select_window(frames, config())
    assert [f["frame"] for f in selected] == [1, 2]
    assert audit["passed"] and audit["arrival_frame"] == 2
    assert audit["first_failure_frame"] == 3
    assert frames == before


def test_delayed_callback_uses_event_frame_and_preserves_cutoff_collision():
    frames = [frame(1, 0.), frame(2, 90.), frame(3, 95., collisions=[collision(2)])]
    selected, audit = select_window(frames, config())
    assert not audit["passed"]
    assert audit["first_vehicle_pedestrian_collision_frame"] == 2
    assert selected[-1]["collisions"][0]["frame"] == 2


def test_static_and_other_ego_collisions_do_not_fail_sp():
    events = [collision(2, "static.wall"), dict(collision(2), ego_actor_id=7)]
    _, audit = select_window([frame(1, 0.), frame(2, 90., collisions=events)], config())
    assert audit["passed"]
    assert len(audit["excluded_non_ego_events"]) == 1


def test_limit_before_arrival_and_same_frame_tie():
    _, audit = select_window([frame(1, 0.), frame(2, 50., y=21.), frame(3, 95.)], config())
    assert not audit["passed"] and audit["cutoff_frame"] == 2
    _, audit = select_window([frame(1, 0.), frame(2, 90., speed=42.)], config())
    assert not audit["passed"] and audit["same_frame_goal_failure"]


def test_thresholds_strict_and_historical_policy_not_backfilled():
    _, audit = select_window([frame(1, 50., y=20., speed=150./3.6), frame(2, 90.)], config())
    assert audit["passed"]
    _, audit = select_window([frame(1, 50., y=21.), frame(2, 90.)], config(False))
    assert audit["passed"] and not audit["algorithm_limits_declared"]


def test_destruction_never_implies_arrival_and_out_of_bounds_is_failure():
    c = config(); c["ego_mode"] = "scene_ego"
    c["runtime_summary"]["termination_reason"] = "ego_destroyed"
    _, audit = select_window([frame(1, 0.), frame(2, 70.)], c)
    assert not audit["passed"] and not audit["task_completed"]
    _, audit = select_window([frame(1, 0.), frame(2, 95.)], c,
        dict(failure_events=[dict(frame=2, reason="ego_out_of_bounds", source="terminal_log")]))
    assert not audit["passed"]


def test_missing_evidence_remains_null_not_zero():
    frames = [frame(1, 0.), frame(3, 95.)]
    result = evaluate_leaderboard(frames, config(), offline_policy=POLICY)
    assert result["window_audit"]["status"] == "needs_review"
    assert result["metrics"]["scenario_pass"]["score"] is None
    assert result["metrics"]["leaderboard_driving_score"]["score"] is None


def test_unknown_policy_rejected_and_old_default_preserved():
    with pytest.raises(ValueError):
        evaluate_leaderboard([frame(1, 0.)], config(), offline_policy="unknown")
    frames = [frame(1, 0.), frame(2, 91.)]
    c = config(); c["runtime_summary"]["termination_reason"] = "ego_stalled"
    old = evaluate_leaderboard(frames, c)
    new = evaluate_leaderboard(frames, c, offline_policy=POLICY)
    assert old["evaluation_schema_version"] == "roadtailbench.metrics.v4"
    assert old["metrics"]["route_completion"]["score"] < 1.
    assert new["metrics"]["route_completion"]["score"] == 1.
    assert new["metrics"]["scenario_pass"]["score"] == 1.


def test_expert_uses_configured_endpoint_and_xy_ten_meters():
    c = config(False); c["ego_mode"] = "scene_ego"
    c["reference_trajectory"] = [[0., 0.], [200., 0.]]
    f = frame(2, 90.); f["ego"]["location"][2] = 30.
    _, audit = select_window([frame(1, 89.99), f], c)
    assert audit["passed"] and audit["arrival_frame"] == 2
    assert audit["endpoint_xy"] == (100., 0.)


def test_arrival_survives_later_destroyed_and_out_of_bounds_terminal():
    c = config(False); c["ego_mode"] = "scene_ego"
    c["runtime_summary"]["termination_reason"] = "ego_destroyed"
    _, audit = select_window([frame(1, 0.), frame(2, 95.), frame(3, 120.)], c,
        dict(failure_events=[dict(frame=3, reason="ego_out_of_bounds")]))
    assert audit["passed"] and audit["cutoff_frame"] == 2


def test_collision_after_earlier_failure_cannot_penalize_scored_window():
    selected, audit = select_window([frame(1, 0.), frame(2, 40., y=21.),
        frame(3, 50., collisions=[collision(3)])], config())
    assert not audit["passed"] and audit["cutoff_frame"] == 2
    assert audit["first_vehicle_pedestrian_collision_frame"] is None
    assert not any(f["collisions"] for f in selected)
