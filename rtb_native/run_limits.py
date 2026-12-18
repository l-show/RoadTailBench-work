"""CPU-only observed algorithm failure limits; never overrides vehicle controls."""
import math


def validate_limit(value):
    value = float(value)
    if not math.isfinite(value) or value < 0:
        raise ValueError('Failure limits must be finite nonnegative numbers (0 disables)')
    return value


def limit_policy(max_speed_kmh=150., max_reference_distance_m=20., expert=False):
    return dict(policy='native_algorithm_limits.v1',
                max_speed_kmh=0. if expert else validate_limit(max_speed_kmh),
                max_reference_distance_m=0. if expert else validate_limit(max_reference_distance_m),
                speed_definition='3d_velocity_norm', reference_distance_definition='nearest_xy_polyline_segment',
                applies_to='agent_ego', comparison='strictly_greater', starts_at='rolling_start')


class ObservedLimitFailure(Exception):
    def __init__(self, evidence):
        self.evidence = evidence
        super().__init__(evidence['reason'])


class RunLimitMonitor:
    def __init__(self, reference, policy):
        self.policy = policy
        self.segments = []
        points = [(float(p[0]), float(p[1])) for p in reference]
        if policy['max_reference_distance_m'] and not points:
            raise ValueError('Reference distance limit requires an authored reference trajectory')
        for a, b in zip(points, points[1:]):
            dx, dy = b[0]-a[0], b[1]-a[1]
            norm = dx*dx+dy*dy
            if norm:self.segments.append((a[0], a[1], dx, dy, norm))
        if points and not self.segments:
            self.segments = [(points[0][0], points[0][1], 0., 0., 1.)]

    def reference_distance(self, x, y):
        best = float('inf')
        for ax, ay, dx, dy, norm in self.segments:
            t = max(0., min(1., ((x-ax)*dx+(y-ay)*dy)/norm))
            distance = (x-ax-t*dx)**2+(y-ay-t*dy)**2
            if distance < best:best = distance
        return math.sqrt(best)

    def check(self, position, velocity, frame, simulation_time_s):
        speed = math.sqrt(sum(v*v for v in velocity))*3.6
        distance = (self.reference_distance(position[0], position[1])
                    if self.policy['max_reference_distance_m'] else None)
        speed_limit = self.policy['max_speed_kmh']
        distance_limit = self.policy['max_reference_distance_m']
        reason = ('ego_speed_limit_exceeded' if speed_limit and speed > speed_limit else
                  'ego_reference_distance_exceeded' if distance_limit and distance > distance_limit else None)
        if reason:
            raise ObservedLimitFailure(dict(reason=reason, frame=int(frame), simulation_time_s=float(simulation_time_s),
                position=list(position), velocity=list(velocity), speed_kmh=speed,
                reference_distance_m=distance, limits=dict(self.policy)))
