"""Paper names for stable machine keys; continuous compatibility scores are not BC/HC/SP."""
METRIC_NAMES = {
    "route_completion": ("Route Completion", "RC"),
    "trajectory_adherence": ("Path Alignment", "PA"),
    "collision_penalty": ("Collision-Free Score", "CF"),
    "driving_efficiency": ("Driving Efficiency", "DE"),
    "proximity_risk": ("Proximity Safety", "PS"),
    "comfort": ("Comfort", "CO"),
    "control_stability": ("Control Stability", "CS"),
    "energy_efficiency": ("Energy Efficiency", "EE"),
    "long_tail_hazard_response": ("Hazard Response", "HR"),
    "leaderboard_driving_score": ("Driving Score", "DS"),
    "behavior_capability_score": ("Legacy Continuous Behavior Score", "Legacy-BC"),
    "hazard_capability_score": ("Legacy Continuous Hazard Score", "Legacy-HC"),
    "ability_score": ("Legacy Continuous Ability Score", "Legacy-AC"),
    "scenario_pass": ("Scenario Run Pass", "RunPass"),
    "behavior_scenario_pass": ("Behavior-Label Run Pass", "BehaviorRunPass"),
    "hazard_scenario_pass": ("Hazard-Label Run Pass", "HazardRunPass"),
}


def metric_label(key):
    name, symbol = METRIC_NAMES.get(key, (key.replace("_", " "), key))
    return "%s (%s)" % (name, symbol)
