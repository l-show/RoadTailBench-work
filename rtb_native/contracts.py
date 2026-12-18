"""Explicit runtime contracts, independent of any leaderboard framework."""
import math
from dataclasses import dataclass

EXPERT_ACTOR_PRESENCE_POLICY = 'registered_spawn_first_snapshot.v1'
EXPERT_CLEANUP_POLICY = 'callbacks_fenced_before_early_finish.v1'


@dataclass
class EpisodeLimits:
    fixed_delta_seconds: float = 0.05
    max_ticks: int = 24000
    stall_arm_seconds: float = 5.0
    stall_seconds: float = 8.0
    stall_speed_mps: float = 0.15
    stall_progress_m: float = 0.50


def episode_time_policy():
    limits = EpisodeLimits()
    return dict(policy='native_episode_time.v2', max_ticks=limits.max_ticks,
                fixed_delta_seconds=limits.fixed_delta_seconds,
                max_sim_seconds=limits.max_ticks * limits.fixed_delta_seconds,
                scenario_clock='simulation_snapshot.v1', scenario_duration_cap=False)


class StallMonitor:
    def __init__(self, limits):
        self.limits = limits
        self.since = None
        self.anchor = None

    def update(self, time, xy, speed):
        c = self.limits
        if time < c.stall_arm_seconds or speed > c.stall_speed_mps:
            self.since = self.anchor = None
            return False
        if self.since is None or math.hypot(
                xy[0] - self.anchor[0], xy[1] - self.anchor[1]) >= c.stall_progress_m:
            self.since, self.anchor = time, xy
        return time - self.since >= c.stall_seconds and math.hypot(
            xy[0] - self.anchor[0], xy[1] - self.anchor[1]) < c.stall_progress_m


def validate_control(control):
    # Validation only: do not clamp, inject throttle, or override model braking.
    for key, low, high in (('steer', -1., 1.), ('throttle', 0., 1.), ('brake', 0., 1.)):
        value = float(getattr(control, key))
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError('Invalid model control %s=%s' % (key, value))
    return control
