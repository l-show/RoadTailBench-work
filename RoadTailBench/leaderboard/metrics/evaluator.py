from . import CORE_METRICS
from .ability_score import AbilityScoreMetric
from .capability_score import BehaviorCapabilityScoreMetric, HazardCapabilityScoreMetric
from .composite_score import CompositeScoreMetric
from .completion_policy import evaluation_config
from .names import METRIC_NAMES
from .scenario_pass_rate import ScenarioPassMetric, BehaviorScenarioPassMetric, HazardScenarioPassMetric


def evaluate_leaderboard(frames, config, *, offline_policy=None, evidence=None):
    if offline_policy is not None:
        from .offline_window import evaluate_offline
        return evaluate_offline(frames, config, offline_policy, evidence or {})
    config = evaluation_config(config)
    results = {}
    for metric_cls in CORE_METRICS:
        metric = metric_cls()
        result = metric.compute(frames, config, results)
        results[result["name"]] = result
    for metric in (
        CompositeScoreMetric(),
        BehaviorCapabilityScoreMetric(),
        HazardCapabilityScoreMetric(),
        AbilityScoreMetric(),
        ScenarioPassMetric(),
        BehaviorScenarioPassMetric(),
        HazardScenarioPassMetric(),
    ):
        result = metric.compute(frames, config, results)
        results[result["name"]] = result
    for key, result in results.items():
        result["display_name"], result["symbol"] = METRIC_NAMES[key]
        if key in ("behavior_capability_score", "hazard_capability_score", "ability_score"):
            result["deprecated"] = True
            result["details"]["paper_capability"] = False
    return {
        "evaluation_schema_version": "roadtailbench.metrics.v4",
        "capability_aggregation_schema": "roadtailbench.passability.v1",
        "ego_mode": config["evaluation_ego_mode"],
        "core_metric_count": len(CORE_METRICS),
        "derived_metric_count": 7,
        "scenario_id": config.get("scenario_id", "unknown"),
        "route_id": config.get("route_id", config.get("scenario_id", "unknown")),
        "metrics": results,
    }
