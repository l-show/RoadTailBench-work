"""Explicit, measured rolling-start contract authorized for algorithm episodes."""
import math

DEFAULT_STABILIZATION_TICKS = 5
INITIAL_VELOCITY_CONFIRMATION_POLICY = 'nonstationary_horizontal.v1'
# Reuse the evaluator's stationary-speed boundary; ignore settling/fall velocity.
MIN_INITIAL_HORIZONTAL_SPEED_MPS = .15


def road_speed_limit(metadata):
    value = metadata.get('road_speed_limit_kmh')
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError('metadata.road_speed_limit_kmh must be a positive finite km/h value')
    return float(value)


def motion_sample(ego, snapshot, phase):
    velocity, transform = ego.get_velocity(), ego.get_transform()
    return dict(frame=int(snapshot.frame), simulation_time_s=float(snapshot.timestamp.elapsed_seconds), phase=phase,
        speed_kmh=math.sqrt(velocity.x**2+velocity.y**2+velocity.z**2)*3.6,
        horizontal_speed_kmh=math.hypot(velocity.x,velocity.y)*3.6,
        position=[transform.location.x,transform.location.y,transform.location.z])


def rolling_start(ego, metadata, advance, model_step, release_control, stabilization_ticks, vector_factory,
                  assign_velocity=None):
    """Assign once, verify a real physics frame, then apply native model controls."""
    target = road_speed_limit(metadata)
    if not isinstance(stabilization_ticks, int) or not 0 <= stabilization_ticks <= 200:
        raise ValueError('stabilization_ticks must be between 0 and 200')
    release_control()
    forward = ego.get_transform().get_forward_vector()
    magnitude = math.sqrt(forward.x**2+forward.y**2+forward.z**2)
    if magnitude < .5:raise RuntimeError('Ego forward vector is invalid')
    speed = target/3.6/magnitude
    velocity=vector_factory(x=forward.x*speed,y=forward.y*speed,z=forward.z*speed)
    if assign_velocity is None:ego.set_target_velocity(velocity)
    else:assign_velocity(velocity)
    samples = [motion_sample(ego,advance(),'velocity_confirmation')]
    observed = samples[0]['horizontal_speed_kmh']
    # A physics frame may brake or settle after the one-shot assignment. It
    # need not preserve the requested speed; only a stationary start is invalid.
    if not math.isfinite(samples[0]['speed_kmh']) or not math.isfinite(observed) or observed <= MIN_INITIAL_HORIZONTAL_SPEED_MPS*3.6:
        raise RuntimeError('Initial velocity did not produce horizontal motion: target %.2f, observed %.2f km/h' % (target,observed))
    for _ in range(stabilization_ticks):
        model_step()
        samples.append(motion_sample(ego,advance(),'ego_stabilization'))
    return dict(initial_speed_mode='metadata_road_speed_limit',initial_speed_source='road_speed_limit_kmh',
        target_initial_speed_kmh=target,initial_velocity_assignments=1,
        stabilization_ticks=stabilization_ticks,confirmation_ticks=1,samples=samples,
        initial_velocity_confirmation_policy=INITIAL_VELOCITY_CONFIRMATION_POLICY,
        minimum_initial_horizontal_speed_mps=MIN_INITIAL_HORIZONTAL_SPEED_MPS,
        rolling_ready_after_frame=samples[-1]['frame'])
