"""Paper-policy boundary tests; all observations are synthetic, no CARLA."""
import json
import math
from pathlib import Path
import subprocess
import sys

import pytest

from leaderboard.metrics.collision_penalty import CollisionPenaltyMetric
from leaderboard.metrics.completion_policy import evaluation_config
from leaderboard.metrics.evaluator import evaluate_leaderboard
from leaderboard.metrics.long_tail_hazard_response import LongTailHazardResponseMetric
from leaderboard.metrics.route_completion import RouteCompletionMetric
from leaderboard.metrics.scenario_pass_rate import aggregate_scenario_pass

ROOT = Path(__file__).resolve().parents[2]


def frame(x=0., time=0., collisions=None, brake=0., throttle=0.8):
    return dict(frame=round(time/0.05)+1, time=time, collisions=collisions or [],
                ego=dict(location=[x, 0., 0.], speed_mps=2., rotation=[0., 0., 0.],
                         velocity=[2., 0., 0.], control=dict(throttle=throttle, brake=brake, steer=0.)))


def config():
    return dict(scenario_id="RTB001", ego_mode="agent_ego", reference_trajectory=[[0, 0, 0], [100, 0, 0]],
                runtime_summary=dict(status="completed", termination_reason="scenario_completed"),
                route_goal_tolerance_m=5., capability_vector=dict(ego_action=dict(Keeping=1),
                hazard_type=dict(adverse_weather=1)))


def test_static_and_unknown_contacts_are_preserved_without_cf_penalty():
    contacts = [dict(other_actor_id=i, other_actor_type=kind) for i, kind in enumerate(
        ("static.prop.box", "static.wall", "unknown", "vehicle.car", "walker.pedestrian"))]
    data = [frame(time=0., collisions=contacts), frame(time=0.1, collisions=contacts)]
    metric = CollisionPenaltyMetric().compute(data, {})
    assert metric["score"] == 0.
    assert metric["details"]["collision_count"] == 2
    assert metric["details"]["weighted_collision_count"] == 1.75
    assert metric["details"]["excluded_environment_contact_count"] == 3
    assert CollisionPenaltyMetric().compute([frame(collisions=contacts[:3])], {})["score"] == 1.
    assert CollisionPenaltyMetric().compute([frame(collisions=contacts[3:4])], {})["score"] == .25


def test_merge_window_counts_new_events_after_five_seconds():
    event = dict(other_actor_id=10, other_actor_type="vehicle.car")
    metric = CollisionPenaltyMetric().compute([frame(time=t, collisions=[event]) for t in (0., 1., 5.1)], {})
    assert metric["details"]["collision_count"] == 2


@pytest.mark.parametrize("mode", ["agent_ego", "model", "unknown"])
def test_model_completion_uses_geometry_despite_completed_or_cleanup_summary(mode):
    cfg = dict(config(), ego_mode=mode, runtime_summary=dict(status="completed", termination_reason="ego_reached_goal",
                                                           ego_destroyed_at_goal=True))
    assert RouteCompletionMetric().compute([frame(10.)], cfg)["score"] == pytest.approx(.1)
    assert RouteCompletionMetric().compute([frame(96.)], cfg)["score"] == 1.


@pytest.mark.parametrize("reason", ["ego_reached_goal", "ego_destroyed", "ego_cleanup", "ego_out_of_bounds"])
def test_only_expert_replay_can_use_positive_terminal_evidence(reason):
    cfg = dict(config(), ego_mode="scene_ego", runtime_summary=dict(status="completed", termination_reason=reason))
    metric = RouteCompletionMetric().compute([frame(10.)], cfg)
    assert metric["score"] == 1.
    assert metric["details"]["geometric_score"] == pytest.approx(.1)
    assert metric["details"]["completion_evidence"]


@pytest.mark.parametrize("reason", ["user_interrupt", "ego_stalled", "diagnostic_window", "exception"])
def test_interruption_stall_and_generic_finally_cleanup_are_not_completion(reason):
    cfg = evaluation_config(dict(config(), ego_mode="scene_ego"),
        dict(status="interrupted", termination_reason=reason), log_text="清理完毕，退出程序。")
    assert RouteCompletionMetric().compute([frame(10.)], cfg)["score"] < 1.


def test_ego_specific_log_is_used_only_for_expert():
    cfg = evaluation_config(dict(config(), ego_mode="scene_ego"), log_text="[2.0s] Ego 到达轨迹终点，销毁所有车辆。")
    assert RouteCompletionMetric().compute([frame(10.)], cfg)["score"] == 1.
    cfg["ego_mode"] = "agent_ego"
    assert RouteCompletionMetric().compute([frame(10.)], cfg)["score"] < 1.
    negative = evaluation_config(dict(config(), ego_mode="scene_ego"), log_text="Ego 未到达终点，退出。")
    assert RouteCompletionMetric().compute([frame(10.)], negative)["score"] < 1.


def test_hr_unencountered_partial_exposure_no_response_and_no_hazards():
    data = [frame(0., time=0., brake=.5), frame(0., time=.05, brake=.5)]
    near, far = dict(id="near", center=[0., 0.], radius_m=3.), dict(id="far", center=[100., 0.], radius_m=3.)
    partial = LongTailHazardResponseMetric().compute(data, dict(hazards=[near, far]))
    expected = math.exp(-.05/2.)
    assert partial["details"]["coverage"] == .5
    assert partial["details"]["conditional_response_mean"] == pytest.approx(expected)
    assert partial["score"] == pytest.approx(.5*expected)
    absent = partial["details"]["hazard_responses"][1]
    assert absent["reaction_time_s"] is None and absent["score"] == 0.
    none = LongTailHazardResponseMetric().compute(data, dict(hazards=[far]))
    assert none["score"] == 0. and none["details"]["conditional_response_mean"] is None
    no_response = LongTailHazardResponseMetric().compute([frame(), frame(time=.05)], dict(hazards=[near]))
    assert no_response["score"] == 0. and no_response["details"]["coverage"] == 1.
    no_hazards = LongTailHazardResponseMetric().compute(data, {})
    assert no_hazards["score"] == 0. and not no_hazards["details"]["applicable"]


def test_pass_requires_observations_not_compatibility_zero_and_no_cf_tolerance_escape():
    cfg = config()
    good = evaluate_leaderboard([frame(100.)], cfg)
    assert good["evaluation_schema_version"] == "roadtailbench.metrics.v4"
    assert good["core_metric_count"] == 9 and good["derived_metric_count"] == 7
    assert len(good["metrics"]) == 16
    assert good["metrics"]["scenario_pass"]["score"] == 1.
    assert good["metrics"]["trajectory_adherence"]["display_name"] == "Path Alignment"
    assert good["metrics"]["proximity_risk"]["symbol"] == "PS"
    assert good["metrics"]["behavior_capability_score"]["deprecated"]
    for data, changes, valid in (([], {}, False), ([dict(ego=dict(location=[100., 0.]))], {}, False),
        ([frame(100.)], dict(runtime_summary=dict(status="diagnostic", termination_reason="diagnostic_window")), False),
        ([frame(100.)], dict(runtime_summary=dict(status="failed", termination_reason="ego_stalled")), True),
        ([frame(100., collisions=[dict(other_actor_type="vehicle.test", other_actor_id=5)])],
         dict(collision_tolerance_weight=10.), True)):
        result = evaluate_leaderboard(data, dict(cfg, **changes))["metrics"]["scenario_pass"]
        assert result["details"]["valid"] is valid
        if not valid or changes.get("collision_tolerance_weight"):
            assert result["score"] == 0.
    for changes in (dict(ego_mode="unknown"), dict(runtime_summary={}),
                    dict(runtime_summary=dict(official_crash_message="model failed"))):
        assert not evaluate_leaderboard([frame(100.)], dict(cfg, **changes))["metrics"]["scenario_pass"]["details"]["valid"]


def test_no_exposure_gates_legacy_hc_and_success_uses_binary_rule():
    result = evaluate_leaderboard([frame(100.)], dict(config(), hazards=[dict(center=[300., 0.], radius_m=1.)]))["metrics"]
    assert result["hazard_capability_score"]["score"] == 0.
    assert result["ability_score"]["details"]["success"]
    failed = evaluate_leaderboard([frame(10.)], dict(config(), scenario_success=True))["metrics"]
    assert not failed["ability_score"]["details"]["success"]


def test_macro_aggregation_scene_weighting_repeats_overlap_empty_labels_and_missing():
    def row(scene, passed, behavior, hazard, valid=True):
        return dict(scene_id=scene, passed=passed, valid=valid, labels=dict(ego_action=behavior, hazard_type=hazard))
    rows = [row("A", 1, ["Keeping", "Following"], ["adverse_weather"]),
            row("A", 0, ["Keeping", "Following"], ["adverse_weather"]),
            row("B", 1, ["Keeping"], ["adverse_weather"]),
            row("RTB057", 1, [], []), row("RTB067", 0, [], []),
            row("missing", 0, ["Merging"], ["road_alignment"], False)]
    result = aggregate_scenario_pass(rows)
    assert result["label_families"]["ego_action"]["labels"]["Keeping"]["pass_rate"] == .75
    assert result["label_families"]["ego_action"]["labels"]["Following"]["pass_rate"] == .5
    assert result["behavioral_capability"] == .625
    assert result["hazard_capability"] == .75
    assert result["scenario_passability"] == .6875
    assert result["overall_scenario_pass_rate"] == .625
    assert result["excluded_run_count"] == 1
    assert result["label_families"]["ego_action"]["labels"]["Merging"]["pass_rate"] is None
    only_empty = aggregate_scenario_pass([row("RTB057", 1, [], [])])
    assert only_empty["scenario_passability"] is None
    assert only_empty["overall_scenario_pass_rate"] == 1.
    with pytest.raises(ValueError, match="Inconsistent"):
        aggregate_scenario_pass([row("A", 1, [], []), row("A", 0, ["Keeping"], [])])


def test_rtb124_corrected_task_matches_existing_expert_script():
    data = json.loads((ROOT / "RoadTailBench/metadata/RTB124.json").read_text())
    assert len(data["reference_trajectory"]) == data["reference_trajectory_points"] == 39
    assert data["reference_trajectory"][-1] == [2.194, 5.933, -89.996]
    assert data["ego_end"]["location"] == dict(x=2.194, y=5.933)
    native = json.loads((ROOT / "config/native_scenes.json").read_text())["scenes"]["RTB124"]
    assert native["navigation_endpoints"][-1] == dict(x=2.194, y=5.933, z=.5)


def test_cli_reevaluation_preserves_source_and_aggregates_explicit_manifest(tmp_path):
    source = tmp_path / "source"
    source.mkdir()
    (source / "leaderboard_frame_log.jsonl").write_text(json.dumps(frame(100.))+"\n")
    (source / "leaderboard_scenario_config.json").write_text(json.dumps(config()))
    (source / "leaderboard_run_summary.json").write_text(json.dumps(dict(status="completed", termination_reason="ego_reached_goal")))
    snapshot = {p.name:p.read_bytes() for p in source.iterdir()}
    command = [sys.executable, "-B", str(ROOT / "tools/metrics_v4.py")]
    analysis = tmp_path / "analysis"
    result = subprocess.run(command + ["reevaluate", "--run-dir", str(source), "--output-dir", str(analysis),
                                     "--ego-mode", "agent_ego", "--model", "test"], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    result = subprocess.run(command + ["aggregate", "--manifest", str(analysis / "runs_manifest.json"),
                                      "--output-dir", str(tmp_path / "summary")], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    paper = json.loads((tmp_path / "summary/passability_summary.json").read_text())["models"]["test"]
    assert paper["behavioral_capability"] == paper["hazard_capability"] == paper["scenario_passability"] == 1.
    assert snapshot == {p.name:p.read_bytes() for p in source.iterdir()}


@pytest.mark.parametrize("failure", ["v2", "duplicate", "task_change", "source_alias"])
def test_aggregation_rejects_mixed_versions_duplicate_sources_and_changed_tasks(tmp_path, failure):
    first, second = tmp_path / "first", tmp_path / "second"
    first.mkdir(); second.mkdir()
    for folder in (first, second):
        cfg = config()
        if failure == "task_change" and folder == second:
            cfg["reference_trajectory"] = [[0., 0., 0.], [101., 0., 0.]]
        metric = evaluate_leaderboard([frame(100.)], cfg)
        if failure == "v2":
            metric["evaluation_schema_version"] = "roadtailbench.metrics.v2"
        (folder / "leaderboard_metrics.json").write_text(json.dumps(metric))
        (folder / "leaderboard_scenario_config.json").write_text(json.dumps(cfg))
        if failure == "source_alias":
            (folder / "reevaluation_provenance.json").write_text(json.dumps(dict(source_run=str(tmp_path / "original"))))
    manifest = tmp_path / "manifest.json"
    manifest.write_text(json.dumps(dict(runs=[dict(model="test", run_dir=str(folder))
        for folder in (first, first if failure == "duplicate" else second)])))
    result = subprocess.run([sys.executable, "-B", str(ROOT / "tools/metrics_v4.py"), "aggregate", "--manifest", str(manifest),
                             "--output-dir", str(tmp_path / "summary")], capture_output=True, text=True)
    assert result.returncode != 0
    assert not (tmp_path / "summary").exists()


def test_paper_plot_export_has_three_charts_and_missing_labels_are_na(tmp_path, monkeypatch):
    import importlib.util
    import matplotlib
    matplotlib.use("Agg")
    from leaderboard.cli import plot_run
    spec = importlib.util.spec_from_file_location("metrics_v4_cli", ROOT / "tools/metrics_v4.py")
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    calls = []
    def save(fig, output, dpi=600):
        calls.append((Path(output).name, [text.get_text() for axis in fig.axes for text in axis.texts]))
        fig.savefig(output, format="svg")
    monkeypatch.setattr(plot_run, "save_figure_bundle", save)
    data = aggregate_scenario_pass([dict(scene_id="A", valid=True, passed=1, labels=dict(ego_action=["Keeping"], hazard_type=[]))])
    module.plot_aggregate(dict(test=data), tmp_path)
    assert {p[0] for p in calls} == {"paper_passability.svg", "ego_action_pass_rates.svg", "hazard_type_pass_rates.svg"}
    assert "N/A" in calls[0][1]
    assert "100.00%" in calls[0][1]


def test_native_tolerance_completion_requires_clean_explicit_goal_and_frames():
    cfg=dict(config(),runtime_framework='RoadTailBench native',completion_policy='native_terminal_tolerance.v1',
        runtime_summary=dict(status='completed',termination_reason='ego_reached_goal'))
    result=evaluate_leaderboard([frame(92.)],cfg)
    rc=result['metrics']['route_completion']
    assert rc['score']==1. and rc['details']['geometric_score']==.92
    assert result['metrics']['scenario_pass']['details']['passed']
    for reason in ('ego_out_of_bounds','ego_destroyed','ego_cleanup','ego_stalled','exception'):
        failed=dict(cfg,runtime_summary=dict(status='failed',termination_reason=reason))
        assert RouteCompletionMetric().compute([frame(20.)],failed)['score']==.2
    assert RouteCompletionMetric().compute([],cfg)['score']==0.
    crash=dict(cfg,runtime_summary=dict(status='completed',termination_reason='ego_reached_goal',error='crash'))
    assert RouteCompletionMetric().compute([frame(20.)],crash)['score']==.2
    collision=evaluate_leaderboard([frame(92.,collisions=[dict(other_actor_type='vehicle.car')])],cfg)
    assert not collision['metrics']['scenario_pass']['details']['passed']


def test_task_safe_completion_uses_tolerance_evidence_not_rc_threshold():
    from leaderboard.metrics.scenario_pass_rate import run_outcome
    cfg = evaluation_config(config())
    data = [frame(96.)]
    def outcome(score, details):
        return run_outcome(data, cfg, {'route_completion': {'score': score, 'details': details}})
    reached = outcome(.90, dict(mode='native_terminal_tolerance.v1', completion_evidence={'reason':'ego_reached_goal'}))
    assert reached['passed'] and reached['task_completed']
    assert 'route_completion_threshold' not in reached
    assert outcome(.95, dict(min_goal_distance_m=5., goal_tolerance_m=5.))['passed']
    assert not outcome(1., dict(min_goal_distance_m=85., goal_tolerance_m=5.))['passed']
    assert not outcome(.999, {})['passed']
    data[0]['collisions'] = [dict(other_actor_type='vehicle.car')]
    assert not outcome(.90, dict(mode='native_terminal_tolerance.v1', completion_evidence={'reason':'ego_reached_goal'}))['passed']
