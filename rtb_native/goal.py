"""Configured task endpoint shared by native model and expert observers."""
import math

GOAL_POLICY = 'native_configured_goal.v1'
DEFAULT_GOAL_TOLERANCE_M = 10.


def validate_goal_tolerance(value):
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise ValueError('终点容差必须为大于0的有限数值（米）') from None
    if isinstance(value, bool) or not math.isfinite(result) or result <= 0:
        raise ValueError('终点容差必须为大于0的有限数值（米）')
    return result


def goal_config(tolerance=DEFAULT_GOAL_TOLERANCE_M):
    return dict(completion_policy=GOAL_POLICY,
                route_goal_tolerance_m=validate_goal_tolerance(tolerance))


def observe_goal(config, position, frame):
    """Arrival is inclusive XY distance to ego_end, never navigation progress."""
    point = config.get('ego_end')
    if isinstance(point, dict):
        point = point.get('location', point)
    try:
        x, y = (point['x'], point['y']) if isinstance(point, dict) else point[:2]
        x, y = float(x), float(y)
        px, py = float(position[0]), float(position[1])
        if not all(math.isfinite(v) for v in (x, y, px, py)):raise ValueError()
    except (KeyError, TypeError, ValueError, IndexError):
        raise ValueError('Configured goal requires finite ego_end XY and ego position') from None
    tolerance = validate_goal_tolerance(config['route_goal_tolerance_m'])
    distance = math.hypot(px-x, py-y)
    if distance <= tolerance:
        return dict(source='run_snapshot.ego_end', policy=GOAL_POLICY, frame=int(frame),
                    endpoint_xy=[x, y], position_xy=[px, py], goal_distance_m=distance,
                    goal_tolerance_m=tolerance, distance_definition='ego_point_xy')
    return None
