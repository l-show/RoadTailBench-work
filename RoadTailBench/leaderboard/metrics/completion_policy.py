"""Explicit completion adjudication with auditable terminal tolerance evidence."""
import re


def evaluation_config(config, summary=None, ego_mode=None, log_text=None):
    result = dict(config)
    runtime = dict(config.get("runtime_summary") or {})
    if summary:
        runtime.update(summary)
    if runtime:
        result["runtime_summary"] = runtime
    mode = ego_mode or result.get("ego_mode") or runtime.get("ego_mode")
    if mode in ("model", "agent", "agent_ego"):
        mode = "agent_ego"
    elif mode in ("scene", "expert", "expert_replay", "scene_ego"):
        mode = "scene_ego"
    elif result.get("runtime_framework") == "RoadTailBench native":
        mode = "agent_ego"
    else:
        mode = "unknown"
    result["evaluation_ego_mode"] = mode
    result["ego_mode"] = mode
    evidence = list(result.get("completion_evidence") or [])
    # Deliberately require ego-specific, positive log evidence: generic final
    # cleanup messages are printed on errors/interruption as well.
    if log_text:
        patterns = {
            "ego_goal_log": r"(?:ego|自车)[^\n]*(?:到达[^\n]*终点|reached[^\n]*goal)",
            "ego_out_of_bounds_log": r"(?:ego|自车)[^\n]*(?:出界|越界|out.of.bounds)",
            "ego_cleanup_log": r"(?:ego|自车)[^\n]*(?:清理|销毁|destroyed|cleanup)",
        }
        for kind, pattern in patterns.items():
            for match in re.finditer(pattern, log_text, re.IGNORECASE):
                if re.search(r"未到达|没有到达|未完成|未销毁|not\s+(?:reached|destroyed)|failed", match.group(0), re.IGNORECASE):
                    continue
                evidence.append({"kind": kind, "source": "scenario_log", "text": match.group(0)[:500]})
    result["completion_evidence"] = evidence
    return result


def adjudicate_completion(geometric_result, config):
    config = evaluation_config(config)
    if config.get('completion_policy') == 'native_configured_goal.v1':
        # New native attempts use their saved task endpoint/tolerance. Old
        # terminal and expert cleanup adjudication remains historical only.
        return geometric_result
    runtime = config.get("runtime_summary") or {}
    status = runtime.get("status", config.get("status"))
    reason = runtime.get("termination_reason", config.get("termination_reason", ""))
    if (status in ("interrupted", "diagnostic", "carla_crashed", "exception") or
            reason in ("user_interrupt", "interrupted", "diagnostic_window", "ego_stalled", "exception", "carla_unavailable")):
        return geometric_result
    if config["evaluation_ego_mode"] != "scene_ego":
        # User policy 2026-11-16: native terminal tolerance is a completion
        # observation. Generic cleanup, destruction and out-of-bounds are not.
        if (config["evaluation_ego_mode"] != "agent_ego" or
                config.get("runtime_framework") != "RoadTailBench native" or
                status != "completed" or reason != "ego_reached_goal" or runtime.get("error") or
                runtime.get("result_write_error") or runtime.get("official_crash_message") or
                geometric_result.get("details",{}).get("reason") in ("missing_frames","invalid_missing_route_and_goal")):
            return geometric_result
        return {"name": geometric_result["name"], "score": 1.0, "details": {
            "mode": "native_terminal_tolerance.v1", "ego_mode": "agent_ego",
            "geometric_score": geometric_result["score"], "geometric_details": geometric_result["details"],
            "termination_reason": reason, "completion_evidence": runtime.get("goal_evidence") or
                {"source": "native_runtime_summary", "reason": reason,
                 "legacy_contract": "navigation_progress_gt_99pct_and_goal_distance_lt_10m"}}}
    evidence = list(config["completion_evidence"])
    if reason in ("ego_reached_goal", "ego_destroyed", "ego_cleanup", "ego_out_of_bounds", "out_of_bounds"):
        evidence.append({"kind": reason, "source": "runtime_summary"})
    if runtime.get("ego_destroyed_at_goal"):
        evidence.append({"kind": "ego_destroyed_at_goal", "source": "runtime_summary"})
    valid = {"ego_reached_goal", "ego_destroyed", "ego_cleanup", "ego_out_of_bounds", "out_of_bounds",
             "ego_destroyed_at_goal", "ego_goal_log", "ego_cleanup_log", "ego_out_of_bounds_log"}
    evidence = [item for item in evidence if isinstance(item, dict) and item.get("kind") in valid]
    if not evidence:
        return geometric_result
    return {"name": geometric_result["name"], "score": 1.0, "details": {
        "mode": "expert_replay_completion_policy", "ego_mode": "scene_ego",
        "geometric_score": geometric_result["score"], "geometric_details": geometric_result["details"],
        "termination_reason": reason, "completion_evidence": evidence}}
