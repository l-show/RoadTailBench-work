"""Episode teardown barriers for reusing a CARLA world, outside scored frames."""


def stop_and_destroy_sensors(actors):
    """Stop every callback first; then request destruction of owned sensors."""
    errors = []
    for actor in actors:
        try:actor.stop()
        except Exception as exc:errors.append('stop sensor: '+str(exc))
    for actor in reversed(actors):
        try:actor.destroy()
        except Exception as exc:errors.append('destroy sensor: '+str(exc))
    return errors


def teardown_episode(world, ego, agent, rig, background, logger, traffic_manager, summary):
    """Keep the world synchronous until camera removal and actor cleanup settle.

    These ticks occur AFTER the frame logger is closed and never call the model.
    Only evaluator-owned actors are destroyed. This reduces lifecycle overlap;
    a Python tick is not a proof of an Unreal render-thread GPU fence.
    """
    events, errors = [], []
    cleanup_ticks=[]
    def attempt(name, action):
        try:action();events.append(name)
        except Exception as exc:errors.append(name+': '+str(exc))
    if rig is not None:attempt('stop_sensor_callbacks',rig.stop)
    if logger is not None:
        attempt('finalize_scored_log',lambda:logger.close(summary))
    # Original UniAD owns its calibrated rig; its destroy() releases it.
    if agent is not None:attempt('destroy_model_and_calibrated_sensors',agent.destroy)
    if rig is not None:attempt('destroy_evaluator_sensors',rig.close)
    def cleanup_tick():
        cleanup_ticks.append(world.tick(5.))
    attempt('sensor_removal_tick_1',cleanup_tick)
    attempt('sensor_removal_tick_2',cleanup_tick)
    if background is not None:attempt('destroy_background',background.close)
    if ego is not None:
        attempt('destroy_ego',lambda:ego.destroy() if ego.is_alive else None)
    attempt('actor_removal_tick',cleanup_tick)
    if traffic_manager is not None:
        attempt('traffic_manager_async',lambda:traffic_manager.set_synchronous_mode(False))
    def restore():
        current=world.get_settings();current.synchronous_mode=False;current.fixed_delta_seconds=None
        world.apply_settings(current)
    attempt('world_async',restore)
    return dict(events=events,errors=errors,post_scoring_ticks=len(cleanup_ticks),cleanup_frame_ids=cleanup_ticks,
        render_fence_guaranteed=False,policy='sensor callbacks and sensors removed before background/ego; synchronous until cleanup ends')
