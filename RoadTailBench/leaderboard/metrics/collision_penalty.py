from .base import BaseMetric, MetricResult


DEFAULT_WEIGHTS = {
    "walker": 1.0,
    "vehicle": 0.75,
    "static": 0.35,
    "prop": 0.25,
    "other": 0.5,
}


def collision_weight(event, config):
    type_id = str(event.get("other_actor_type", "unknown")).lower()
    if not type_id.startswith(("walker.", "vehicle.")):
        return 0.0
    role = str(event.get("role_name", "")).lower()
    custom = config.get("collision_type_weights", {})
    for key, value in custom.items():
        if str(key).lower() in type_id:
            return float(value)
    if role in {"ignored", "sensor", "decorative"}:
        return 0.0
    if type_id.startswith("walker."):
        return DEFAULT_WEIGHTS["walker"]
    if type_id.startswith("vehicle."):
        return DEFAULT_WEIGHTS["vehicle"]
    if type_id.startswith("static.prop") or "prop" in type_id:
        return DEFAULT_WEIGHTS["prop"]
    if type_id.startswith("static."):
        return DEFAULT_WEIGHTS["static"]
    return DEFAULT_WEIGHTS["other"]


class CollisionPenaltyMetric(BaseMetric):
    name = "collision_penalty"

    def compute(self, frames, config, context=None):
        window_s = float(config.get("collision_merge_window_s", 5.0))
        seen = {}
        collisions = []
        excluded = []
        for frame in frames:
            t = float(frame.get("time", frame.get("frame", 0) * 0.05))
            for event in frame.get("collisions", []):
                key = (
                    event.get("other_actor_id"),
                    event.get("other_actor_type", "unknown"),
                    event.get("type", "collision"),
                )
                if key in seen and t - seen[key] <= window_s:
                    continue
                seen[key] = t
                enriched = dict(event)
                enriched["severity_weight"] = collision_weight(event, config)
                enriched["time"] = t
                if str(event.get("other_actor_type", "")).lower().startswith(("vehicle.", "walker.")):
                    collisions.append(enriched)
                else:
                    excluded.append(enriched)
        weighted = sum(float(event.get("severity_weight", 0.0)) for event in collisions)
        tolerance = float(config.get("collision_tolerance_weight", 0.0))
        # Type weights are direct score penalties: walker=1.0 therefore yields
        # score 0.0, while vehicle=0.75 yields score 0.25.  Do not divide by
        # a hidden normalization scale; doing so would make a severe collision
        # look deceptively mild (the previous default produced 0.625).
        score = max(0.0, 1.0 - max(0.0, weighted - tolerance))
        return MetricResult.make(self.name, score, {
            "collision_count": len(collisions),
            "weighted_collision_count": weighted,
            "collision_tolerance_weight": tolerance,
            "collision_penalty_scale": 1.0,
            "collisions": collisions,
            "collision_scope": "vehicles_and_pedestrians_only",
            "excluded_environment_contact_count": len(excluded),
            "excluded_environment_contacts": excluded,
        })
