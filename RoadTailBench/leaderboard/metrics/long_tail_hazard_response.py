import math

from .base import BaseMetric, MetricResult
from ..core.extractors import control, ego, location_xy, speed_mps
from ..core.geometry import clamp, distance2


class LongTailHazardResponseMetric(BaseMetric):
    name = "long_tail_hazard_response"

    def compute(self, frames, config, context=None):
        hazards = config.get("hazards", [])
        if not hazards:
            return MetricResult.make(self.name, 0.0, {"reason": "no_hazard_events", "applicable": False,
                "coverage": 0.0, "conditional_response_mean": None, "total_hazard_count": 0,
                "encountered_hazard_count": 0, "unencountered_hazard_count": 0, "hazard_responses": []})
        tau = float(config.get("response_tau_s", 2.0))
        results = []
        for hazard in hazards:
            center = tuple(hazard.get("center", [0.0, 0.0])[:2])
            risk_radius = float(hazard.get("radius_m", hazard.get("radius", 10.0)))
            enter_time, response_time, min_distance, min_speed = None, None, float("inf"), float("inf")
            prev_speed = None
            entry_speed = None
            response_reason = None
            response_streak = 0
            for frame in frames:
                t = float(frame.get("time", frame.get("frame", 0) * 0.05))
                e = ego(frame)
                d = distance2(location_xy(e), center)
                cur_speed = speed_mps(e)
                min_distance = min(min_distance, d)
                min_speed = min(min_speed, cur_speed)
                if enter_time is None and d <= risk_radius:
                    enter_time = t
                    entry_speed = cur_speed
                if enter_time is not None and response_time is None:
                    c = control(e)
                    braking = float(c.get("brake", 0.0)) >= float(config.get("response_brake_threshold", 0.20))
                    steering = abs(float(c.get("steer", 0.0))) >= float(config.get("response_steer_threshold", 0.25))
                    throttle_release = float(c.get("throttle", 0.0)) <= float(config.get("response_throttle_release_threshold", 0.05))
                    slowing = prev_speed is not None and (prev_speed - cur_speed) >= float(config.get("response_speed_drop_mps", 0.4))
                    cumulative_drop = entry_speed is not None and (entry_speed - cur_speed) >= float(config.get("response_cumulative_speed_drop_mps", 1.5))
                    triggered = slowing or cumulative_drop or braking or steering or throttle_release
                    response_streak = response_streak + 1 if triggered else 0
                    if response_streak >= int(config.get("response_min_consecutive_frames", 2)):
                        response_time = t
                        if cumulative_drop or slowing:
                            response_reason = "speed_drop"
                        elif braking:
                            response_reason = "brake"
                        elif throttle_release:
                            response_reason = "throttle_release"
                        else:
                            response_reason = "steer"
                prev_speed = cur_speed
            if enter_time is None:
                score, rt, reason = 0.0, None, "not_encountered"
            elif response_time is None:
                score, rt, reason = 0.0, None, "no_response"
            else:
                rt = max(0.0, response_time - enter_time)
                score = math.exp(-rt / tau)
                reason = "responded"
            results.append({
                "id": hazard.get("id"),
                "type": hazard.get("type"),
                "risk_radius_m": risk_radius,
                "reaction_time_s": rt,
                "enter_time_s": enter_time,
                "response_time_s": response_time,
                "min_distance_m": min_distance if math.isfinite(min_distance) else None,
                "min_speed_kmh": min_speed * 3.6 if min_speed < float("inf") else None,
                "entry_speed_kmh": entry_speed * 3.6 if entry_speed is not None else None,
                "speed_drop_kmh": (entry_speed - min_speed) * 3.6 if entry_speed is not None and min_speed < float("inf") else None,
                "reason": reason,
                "response_reason": response_reason,
                "score": score,
            })
        encountered = [r for r in results if r["reason"] != "not_encountered"]
        conditional = sum(r["score"] for r in encountered) / len(encountered) if encountered else None
        coverage = len(encountered) / len(results)
        score = sum(r["score"] for r in results) / len(results)
        return MetricResult.make(self.name, score, {
            "hazard_responses": results,
            "aggregation": "coverage_times_conditional_response_mean",
            "applicable": True,
            "coverage": coverage,
            "conditional_response_mean": conditional,
            "total_hazard_count": len(results),
            "encountered_hazard_count": len(encountered),
            "unencountered_hazard_count": len(results) - len(encountered),
        })
