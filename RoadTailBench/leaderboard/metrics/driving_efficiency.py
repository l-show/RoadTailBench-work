import math

from .base import BaseMetric, MetricResult
from ..core.geometry import clamp, polyline_lengths
from ..core.trajectory import reference_xy
from ..core.extractors import ego, speed_mps
from .speed_appropriateness import active_hazard_speed


class DrivingEfficiencyMetric(BaseMetric):
    name = "driving_efficiency"

    def compute(self, frames, config, context=None):
        if not frames:
            return MetricResult.make(self.name, 0.0, {"reason": "missing_frames"})
        route = reference_xy(config)
        if len(route) < 2:
            return MetricResult.make(self.name, 0.0, {"reason": "missing_route"})

        elapsed, time_quality, time_anomalies = _simulation_elapsed(frames)
        route_length = polyline_lengths(route)[-1]
        # Road speed limit is the scenario's legal/engineering reference.  Keep
        # the old speed_limit/reference_speed fallbacks for older configs.
        speed_kmh = float(config.get(
            "road_speed_limit_kmh",
            config.get("speed_limit_kmh", config.get("reference_speed_kmh", 50.0)),
        ))
        expected = route_length / max(speed_kmh / 3.6, 0.1)
        route_score = float((context or {}).get("route_completion", {}).get("score", 1.0))

        # Speed appropriateness is folded into this single efficiency metric:
        # time-to-complete captures low speed/no progress, while this term keeps
        # the existing explicit overspeed policy (including hazard speed caps).
        speed_scores = []
        speed_limit_tolerance = float(config.get("speed_limit_tolerance_kmh", 3.0)) / 3.6
        hazard_tolerance_ratio = float(config.get("hazard_speed_tolerance_ratio", 0.25))
        # Legacy hand-authored configs may not carry road_speed_limit_kmh and
        # historically used this metric as time-only efficiency.  Keep that
        # behavior for compatibility; generated scenario metadata always has
        # the explicit road limit and therefore uses the merged score.
        merge_overspeed = "road_speed_limit_kmh" in config
        for frame in frames:
            actual = speed_mps(ego(frame))
            hazard_speed, _ = active_hazard_speed(frame, config)
            if hazard_speed is not None:
                allowed = hazard_speed * (1.0 + hazard_tolerance_ratio)
                hard = max(allowed + hazard_speed, allowed + 0.1)
                speed_scores.append(1.0 - clamp(max(0.0, actual - allowed) / max(hard - allowed, 0.1)))
            else:
                limit = speed_kmh / 3.6
                speed_scores.append(1.0 - clamp(max(0.0, actual - limit - speed_limit_tolerance) / max(limit, 0.1)))
        overspeed_score = (sum(speed_scores) / len(speed_scores)) if (merge_overspeed and speed_scores) else 1.0

        if not time_quality:
            return MetricResult.make(self.name, 0.0, {
                "mode": "simulation_time_to_goal",
                "reason": "invalid_simulation_timestamps",
                "elapsed_sim_seconds": elapsed,
                "expected_duration_s": expected,
                "route_length_m": route_length,
                "road_speed_limit_kmh": speed_kmh,
                "route_completion_gate": route_score,
                "overspeed_score": overspeed_score,
                "timestamp_anomalies": time_anomalies,
            })

        if elapsed <= expected:
            time_score = 1.0
        else:
            hard_ratio = float(config.get("efficiency_hard_time_ratio", 2.0))
            ratio = elapsed / max(expected, 0.1)
            time_score = 1.0 - clamp((ratio - 1.0) / max(hard_ratio - 1.0, 0.1))
        score = clamp(time_score * overspeed_score * route_score)
        return MetricResult.make(self.name, score, {
            "mode": "simulation_time_to_goal",
            "elapsed_sim_seconds": elapsed,
            "expected_duration_s": expected,
            "route_length_m": route_length,
            "road_speed_limit_kmh": speed_kmh,
            "route_completion_gate": route_score,
            "overspeed_score": overspeed_score,
            "speed_limit_tolerance_kmh": speed_limit_tolerance * 3.6,
            "hazard_speed_tolerance_ratio": hazard_tolerance_ratio,
            "timestamp_anomalies": time_anomalies,
        })


def _simulation_elapsed(frames):
    """Return elapsed simulation time and reject malformed/virtual time.

    CARLA timestamps are simulation time, so they are independent of host
    hardware.  Missing, non-monotonic, or contradictory frame/timestamp data
    must not silently turn into a zero-second (perfect-efficiency) run.
    """
    if len(frames) < 2:
        return 0.0, False, ["too_few_frames"]
    anomalies = []
    times = []
    frame_ids = []
    for index, frame in enumerate(frames):
        raw_time = frame.get("time")
        try:
            value = float(raw_time)
        except (TypeError, ValueError):
            anomalies.append(f"invalid_time_at_{index}")
            value = float("nan")
        if not math.isfinite(value):
            anomalies.append(f"non_finite_time_at_{index}")
        times.append(value)
        if "frame" in frame:
            try:
                frame_ids.append(int(frame["frame"]))
            except (TypeError, ValueError):
                anomalies.append(f"invalid_frame_id_at_{index}")
                frame_ids.append(None)
        else:
            frame_ids.append(None)
    for i in range(1, len(times)):
        if not math.isfinite(times[i - 1]) or not math.isfinite(times[i]):
            continue
        dt = times[i] - times[i - 1]
        if dt <= 0.0:
            anomalies.append(f"non_monotonic_time_at_{i}")
        if frame_ids[i] is not None and frame_ids[i - 1] is not None:
            gap = frame_ids[i] - frame_ids[i - 1]
            if gap <= 0:
                anomalies.append(f"non_monotonic_frame_at_{i}")
            # scene_ego scripts own world.tick(), while the runner samples via
            # wait_for_tick(); skipped CARLA frame ids are therefore expected
            # when the logger is not attached to every server tick.  Preserve
            # them as a quality warning rather than invalidating valid sim time.
            if gap > 1:
                anomalies.append(f"frame_gap_at_{i}")
    fatal = [item for item in anomalies if not item.startswith("frame_gap_at_")]
    if fatal or not math.isfinite(times[-1] - times[0]):
        return 0.0, False, anomalies or ["invalid_elapsed"]
    return max(0.0, times[-1] - times[0]), True, anomalies
