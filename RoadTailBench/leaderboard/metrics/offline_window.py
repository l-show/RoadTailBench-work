"""Explicit, CPU-only paper rescoring. Never changes the online default policy.

The caller supplies a frozen run config/runtime_summary and optional terminal
evidence. Observed ego point positions, not navigation completion or RC scores,
establish arrival. Unknown observations remain null, never synthetic failures.
"""
import copy
import json
import math

from . import CORE_METRICS
from .composite_score import CompositeScoreMetric
from .names import METRIC_NAMES
from .scenario_pass_rate import labels_for
from ..core.geometry import point_xy, project_point_to_polyline
from ..core.trajectory import reference_xy

POLICY = "paper_arrival_window_10m.v1"
LIMIT_POLICY = "native_algorithm_limits.v1"


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def select_window(frames, config, evidence=None):
    evidence = evidence or {}
    issues, warnings = [], []
    summary = config.get("runtime_summary") or {}
    goal = None
    try:
        goal = point_xy(config["ego_end"])
        if not all(finite(x) for x in goal):
            goal = None
    except (KeyError, TypeError, ValueError, IndexError):
        pass
    if goal is None:
        issues.append("missing_configured_task_endpoint")
    if not frames:
        issues.append("missing_frames")
    ids = [f.get("frame") for f in frames]
    valid_ids = all(isinstance(f, int) and not isinstance(f, bool) for f in ids)
    if not valid_ids or any(b <= a for a, b in zip(ids, ids[1:])):
        issues.append("invalid_frame_clock")
    elif any(b != a + 1 for a, b in zip(ids, ids[1:])):
        issues.append("missing_owned_frames")
    times = [f.get("time") for f in frames]
    if not all(finite(t) for t in times) or any(b <= a for a, b in zip(times, times[1:]) if finite(a) and finite(b)):
        issues.append("invalid_simulation_clock")
    positions = [f.get("ego", {}).get("location") for f in frames]
    if any(not isinstance(p, (list, tuple)) or len(p) < 2 or not all(finite(x) for x in p[:2]) for p in positions):
        issues.append("missing_ego_position")
    policy = config.get("algorithm_run_limits") or {}
    active = policy.get("policy") == LIMIT_POLICY and config.get("ego_mode") in ("agent_ego", "model")
    if config.get("ego_mode") in ("agent_ego", "model") and not active:
        warnings.append("historical_algorithm_limits_undeclared")
    route = reference_xy(config)
    if active and policy.get("max_reference_distance_m", 0) and len(route) < 2:
        issues.append("missing_limit_reference")
    arrival = None
    failure_events = []
    if not issues:
        for f, pos in zip(frames, positions):
            if arrival is None and math.hypot(pos[0] - goal[0], pos[1] - goal[1]) <= 10.0:
                arrival = f["frame"]
            if active:
                vmax, dmax = policy.get("max_speed_kmh", 0), policy.get("max_reference_distance_m", 0)
                velocity = f.get("ego", {}).get("velocity")
                if vmax and (not isinstance(velocity, (list, tuple)) or len(velocity) != 3 or not all(finite(v) for v in velocity)):
                    issues.append("missing_3d_velocity_for_limit")
                    break
                speed = math.sqrt(sum(v*v for v in velocity)) * 3.6 if vmax else None
                distance = project_point_to_polyline(pos[:2], route)[1] if dmax else None
                reason = ("ego_speed_limit_exceeded" if vmax and speed > vmax else
                          "ego_reference_distance_exceeded" if dmax and distance > dmax else None)
                if reason:
                    failure_events.append(dict(frame=f["frame"], reason=reason, source="frame_reconstruction",
                                               speed_kmh=speed, reference_distance_m=distance))
                    break
    for event in evidence.get("failure_events", []):
        if event.get("reason") in ("ego_speed_limit_exceeded", "ego_reference_distance_exceeded") and not active:
            warnings.append("ignored_limit_event_without_declared_policy")
            continue
        if isinstance(event.get("frame"), int):
            failure_events.append(dict(event))
        else:
            issues.append("unlocated_failure_event")
    failure = min(failure_events, key=lambda x: x["frame"]) if failure_events else None
    last = ids[-1] if frames and valid_ids else None
    candidates = [v for v in (arrival, failure["frame"] if failure else None, last) if v is not None]
    cutoff = min(candidates) if candidates else None
    # Arrival found after a reconstructed failure is irrelevant. Preserve raw
    # geometric arrival separately using the complete observed frame series.
    raw_arrival = None
    if goal and valid_ids and "missing_ego_position" not in issues:
        raw_arrival = next((f["frame"] for f, p in zip(frames, positions)
                            if math.hypot(p[0]-goal[0], p[1]-goal[1]) <= 10.), None)
    if cutoff is not None and ids and cutoff < ids[0]:
        issues.append("failure_before_logged_scoring_window")
    elif cutoff is not None and cutoff not in ids:
        issues.append("missing_cutoff_frame")
    selected = [dict(f, collisions=[]) for f in frames if cutoff is not None and valid_ids and f["frame"] <= cutoff]
    by_id = {f["frame"]: f for f in selected}
    first_collision = None
    raw_collisions, excluded, seen = [], [], set()
    event_rows = []
    for f in frames:
        if not isinstance(f.get("collisions"), list):
            if cutoff is not None and f.get("frame", cutoff + 1) <= cutoff:
                issues.append("missing_collision_observations")
            continue
        event_rows.extend((e, f["frame"], "frame_log") for e in f["collisions"])
    event_rows.extend((e, e.get("frame"), "supplemental_ego_sensor") for e in evidence.get("collision_events", []))
    for event, written_frame, source in event_rows:
        frame = event.get("frame")
        if not isinstance(frame, int):
            issues.append("collision_missing_event_frame")
            continue
        if cutoff is None or frame > cutoff or (ids and frame < ids[0]):
            continue
        kind = str(event.get("other_actor_type", "")).lower()
        if not kind or kind == "unknown":
            issues.append("unknown_collision_object_type")
        # Explicit events involving another ego are not ego sensor evidence.
        ego_id = frames[0].get("ego", {}).get("id") if frames else None
        if event.get("ego_actor_id", ego_id) != ego_id:
            excluded.append(dict(event, excluded_reason="not_evaluated_ego"))
            continue
        key = (frame, event.get("other_actor_id"), kind, tuple(event.get("normal_impulse") or []))
        if key in seen:
            continue
        seen.add(key)
        if frame not in by_id:
            issues.append("collision_event_frame_not_logged")
            continue
        normalized = dict(event)
        by_id[frame]["collisions"].append(normalized)
        if written_frame != frame:
            warnings.append("collision_callback_frame_reassigned")
        raw_collisions.append(dict(event_frame=frame, written_frame=written_frame, source=source,
                                   other_actor_type=kind, other_actor_id=event.get("other_actor_id")))
        if kind.startswith(("vehicle.", "walker.")):
            first_collision = frame if first_collision is None else min(first_collision, frame)
    if not summary.get("status") or not summary.get("termination_reason"):
        issues.append("missing_terminal_observation")
    if summary.get("status") in ("diagnostic", "interrupted", "exception", "carla_crashed", "carla_unavailable") or summary.get("error") or summary.get("result_write_error"):
        issues.append("original_run_invalid")
    if evidence.get("unlocated_ego_out_of_bounds"):
        issues.append("unlocated_ego_out_of_bounds")
    # Existing rules only: no road polygon / no new off-road test is inferred.
    reached = raw_arrival is not None and (not failure or raw_arrival <= failure["frame"])
    failed_before_or_at_goal = bool(failure and (raw_arrival is None or failure["frame"] <= raw_arrival))
    passed = None if issues else bool(reached and not failed_before_or_at_goal and first_collision is None)
    audit = dict(policy=POLICY, endpoint_source="run_snapshot.ego_end", endpoint_xy=goal,
        goal_tolerance_m=10.0, distance_definition="ego_point_xy", raw_arrival_frame=raw_arrival,
        arrival_frame=raw_arrival if reached else None, first_vehicle_pedestrian_collision_frame=first_collision,
        first_failure_frame=failure["frame"] if failure else None, failure_evidence=failure,
        cutoff_frame=cutoff, cutoff_inclusive=True, original_last_frame=last,
        original_frame_count=len(frames), scored_frame_count=len(selected),
        post_cutoff_frame_count=len(frames)-len(selected), original_termination_reason=summary.get("termination_reason"),
        passed=passed, status="needs_review" if issues else "resolved", task_completed=reached,
        same_frame_goal_failure=bool(failure and raw_arrival == failure["frame"]),
        issues=sorted(set(issues)), warnings=sorted(set(warnings)), collision_event_audit=raw_collisions,
        excluded_non_ego_events=excluded, algorithm_limits_declared=active,
        failure_events=failure_events, road_boundary_policy="existing_observed_rules_only")
    return selected, audit


def evaluate_offline(frames, config, policy, evidence):
    if policy != POLICY:
        raise ValueError("Unknown offline scoring policy: " + str(policy))
    selected, audit = select_window(frames, config, evidence)
    scoring_config = copy.deepcopy(config)
    scoring_config.update(offline_scoring_policy=POLICY, route_goal_tolerance_m=10.0)
    results = {}
    if not audit["issues"]:
        for cls in CORE_METRICS:
            value = cls().compute(selected, scoring_config, results)
            results[value["name"]] = value
        value = CompositeScoreMetric().compute(selected, scoring_config, results)
        results[value["name"]] = value
    else:
        for cls in CORE_METRICS + [CompositeScoreMetric]:
            results[cls.name] = dict(name=cls.name, score=None, details=dict(reason="needs_evidence_review", issues=audit["issues"]))
    for key, result in results.items():
        result["display_name"], result["symbol"] = METRIC_NAMES[key]
    results["scenario_pass"] = dict(name="scenario_pass", score=None if audit["passed"] is None else float(audit["passed"]),
        display_name="Scenario Passability (single run)", symbol="RunPass", details=dict(audit,
        labels={g: labels_for(config, g) for g in ("ego_action", "hazard_type")}))
    return dict(evaluation_schema_version="roadtailbench.metrics.offline.v1", offline_scoring_policy=POLICY,
        scenario_id=config.get("scenario_id"), metrics=results, window_audit=audit,
        effective_scoring_overrides=dict(route_goal_tolerance_m=10., completion_policy="geometric_first_arrival",
                                         road_boundary_policy="existing_observed_rules_only"))
