"""Observed run outcomes and scenario/label macro averages for the paper."""
import math

from .base import BaseMetric, MetricResult
from .capability_score import (EGO_ACTIONS, HAZARD_TYPES, LEGACY_EGO_ACTION_ALIASES,
                               LEGACY_HAZARD_TYPE_ALIASES, selected_capabilities)


def labels_for(config, group):
    names, legacy, aliases = ((EGO_ACTIONS, "behavior", LEGACY_EGO_ACTION_ALIASES)
                              if group == "ego_action" else
                              (HAZARD_TYPES, "hazard", LEGACY_HAZARD_TYPE_ALIASES))
    selected = selected_capabilities(config, group, names, legacy, aliases)
    # Prefer explicit vectors, including an intentionally empty vector.
    if config.get("capability_vector"):
        return [name for name in names if selected[name]]
    if group == "ego_action":
        return sorted({aliases.get(name, name) for name in config.get("ego_actions", [])} & set(names))
    chinese = dict(zip(("交通标志标线", "隔离防护", "控速设施", "照明设施", "道路交叉", "路面情况",
                        "道路线形", "视距不良", "限界侵入", "恶劣天气"), HAZARD_TYPES))
    return sorted({chinese.get(name, aliases.get(name, name)) for name in config.get("hazard_labels", [])} & set(names))


def task_completion(route_result):
    """Use adjudicated terminal/goal-tolerance evidence, never an RC cutoff."""
    details = route_result.get("details", {})
    mode = details.get("mode")
    if mode in ("native_terminal_tolerance.v1", "expert_replay_completion_policy"):
        return bool(details.get("completion_evidence"))
    distance, tolerance = details.get("min_goal_distance_m"), details.get("goal_tolerance_m")
    return bool(isinstance(distance, (int, float)) and isinstance(tolerance, (int, float))
                and math.isfinite(distance) and math.isfinite(tolerance)
                and 0 <= distance <= tolerance)


def review_saved_outcome(outcome, route_result, summary=None):
    """Reconcile archived observations without modifying their source files."""
    result = dict(outcome)
    count = outcome.get("vehicle_pedestrian_collision_events")
    valid = bool(outcome.get("valid")) and isinstance(count, (int, float)) and math.isfinite(count)
    completed = task_completion(route_result)
    end = (summary or {}).get("termination_reason")
    limit_failed = bool(outcome.get("algorithm_limit_failure") or end in (
        "ego_speed_limit_exceeded", "ego_reference_distance_exceeded"))
    result.update(valid=valid, passed=bool(valid and completed and count == 0 and not limit_failed and not outcome.get('configured_goal_failure')),
                  task_completed=completed, pass_criterion="scenario_run_pass.completion_evidence.v1")
    result.pop("route_completion_threshold", None)
    return result


def run_outcome(frames, config, context):
    """A zero with valid=false is a compatibility placeholder, never a failure observation."""
    reasons = []
    summary = config.get("runtime_summary") or {}
    status, end = summary.get("status"), summary.get("termination_reason")
    if not status or not end:
        reasons.append("missing_terminal_observation")
    if not frames:
        reasons.append("missing_frames")
    if status in ("diagnostic", "interrupted", "exception", "carla_crashed", "carla_unavailable") or end in (
            "diagnostic_window", "interrupted", "user_interrupt", "exception", "carla_unavailable", "wall_timeout"):
        reasons.append("incomplete_or_diagnostic_run")
    if summary.get("error") or summary.get("result_write_error"):
        reasons.append("runtime_error")
    if summary.get("official_crash_message"):
        reasons.append("runtime_error")
    if config.get("evaluation_ego_mode", config.get("ego_mode")) not in ("agent_ego", "scene_ego", "model"):
        reasons.append("missing_evaluation_mode")
    if not frames or not all("collisions" in frame and isinstance(frame.get("collisions"), list) for frame in frames):
        reasons.append("missing_collision_observations")
    elif any(not str(event.get("other_actor_type", "")).strip() or
             str(event.get("other_actor_type", "")).lower() == "unknown"
             for frame in frames for event in frame["collisions"]):
        reasons.append("unknown_collision_object_type")
    if any(not isinstance(frame.get("ego"), dict) or not frame["ego"].get("location") for frame in frames):
        reasons.append("missing_ego_position")
    rc = context.get("route_completion", {})
    route = rc.get("score")
    if route is None or not math.isfinite(float(route)) or rc.get("details", {}).get("reason") in (
            "missing_frames", "invalid_missing_route_and_goal"):
        reasons.append("missing_completion_evidence")
    collision_count = sum(1 for frame in frames for event in frame.get("collisions", [])
                          if str(event.get("other_actor_type", "")).lower().startswith(("vehicle.", "walker.")))
    valid = not reasons
    limit_failed = bool(config.get('algorithm_run_limits', {}).get('policy') == 'native_algorithm_limits.v1' and
                        end in ('ego_speed_limit_exceeded', 'ego_reference_distance_exceeded'))
    completed = task_completion(rc)
    goal_policy_failed = config.get('completion_policy') == 'native_configured_goal.v1' and end in (
        'ego_out_of_bounds', 'out_of_bounds', 'authored_goal_before_configured_endpoint')
    return dict(valid=valid, passed=bool(valid and not limit_failed and not goal_policy_failed and completed and collision_count == 0),
                invalid_reasons=sorted(set(reasons)), route_completion=route,
                vehicle_pedestrian_collision_events=collision_count, task_completed=completed,
                pass_criterion="scenario_run_pass.completion_evidence.v1",
                **({"configured_goal_failure": end} if goal_policy_failed else {}),
                **({"algorithm_limit_failure": end} if limit_failed else {}),
                labels={group: labels_for(config, group) for group in ("ego_action", "hazard_type")})


class ScenarioPassMetric(BaseMetric):
    name = "scenario_pass"

    def compute(self, frames, config, context=None):
        details = run_outcome(frames, config, context or {})
        details["mode"] = "observed_binary_run_outcome"
        return MetricResult.make(self.name, float(details["passed"]), details)


class LabelScenarioPassMetric(BaseMetric):
    def compute(self, frames, config, context=None):
        outcome = (context or {}).get("scenario_pass", {}).get("details") or run_outcome(frames, config, context or {})
        selected = outcome["labels"][self.group]
        score = float(outcome["passed"]) if selected else 0.0
        return MetricResult.make(self.name, score, dict(valid=outcome["valid"],
            applicable=bool(selected), group=self.group, selected_capabilities=selected,
            per_label_outcomes={name: float(outcome["passed"]) if outcome["valid"] else None for name in selected},
            mode="single_run_label_outcome_not_dataset_capability"))


class BehaviorScenarioPassMetric(LabelScenarioPassMetric):
    name, group = "behavior_scenario_pass", "ego_action"


class HazardScenarioPassMetric(LabelScenarioPassMetric):
    name, group = "hazard_scenario_pass", "hazard_type"


def aggregate_scenario_pass(records):
    """records contain scene_id, valid, passed and labels; caller isolates each model/policy."""
    scenes, excluded = {}, []
    for record in records:
        scene_id = record.get("scene_id")
        labels = {group: sorted(set(record.get("labels", {}).get(group, []))) for group in ("ego_action", "hazard_type")}
        if not record.get("valid") or record.get("passed") not in (0, 1, False, True) or not scene_id:
            excluded.append(record)
            continue
        entry = scenes.setdefault(scene_id, dict(labels=labels, outcomes=[]))
        if entry["labels"] != labels:
            raise ValueError("Inconsistent metadata labels for scenario " + str(scene_id))
        entry["outcomes"].append(int(record["passed"]))
    for entry in scenes.values():
        entry["valid_runs"] = len(entry["outcomes"])
        entry["pass_proportion"] = sum(entry["outcomes"]) / entry["valid_runs"]
    families = {}
    for group, names in (("ego_action", EGO_ACTIONS), ("hazard_type", HAZARD_TYPES)):
        per_label = {}
        for label in names:
            samples = [item["pass_proportion"] for item in scenes.values() if label in item["labels"][group]]
            per_label[label] = dict(scene_count=len(samples), pass_rate=sum(samples) / len(samples) if samples else None)
        rates = [item["pass_rate"] for item in per_label.values() if item["pass_rate"] is not None]
        families[group] = dict(labels=per_label, sampled_label_count=len(rates),
                               macro_average=sum(rates) / len(rates) if rates else None)
    bc, hc = families["ego_action"]["macro_average"], families["hazard_type"]["macro_average"]
    return dict(schema_version="roadtailbench.passability.v1", metric_policy="roadtailbench.metrics.v4",
        paper_metric_names=dict(behavioral_capability="Behavioral Capability (BC)",
            hazard_capability="Hazard Capability (HC)", scenario_passability="Scenario Passability (SP)"),
        aggregation="run_mean_then_equal_scene_label_mean_then_equal_family_mean",
        behavioral_capability=bc, hazard_capability=hc,
        scenario_passability=(bc + hc) / 2 if bc is not None and hc is not None else None,
        overall_scenario_pass_rate=sum(s["pass_proportion"] for s in scenes.values()) / len(scenes) if scenes else None,
        scene_count=len(scenes), valid_run_count=sum(s["valid_runs"] for s in scenes.values()),
        excluded_run_count=len(excluded), excluded_runs=excluded, scenes=scenes, label_families=families)
