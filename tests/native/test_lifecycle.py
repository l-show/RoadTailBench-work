"""Sensor-first teardown is outside scoring and resilient to partial failures."""
from types import SimpleNamespace as S

from rtb_native.lifecycle import teardown_episode, stop_and_destroy_sensors
from rtb_native.health import HealthWindow


def test_all_callbacks_stopped_before_any_sensor_destroy():
    calls=[]
    actors=[S(stop=lambda i=i:calls.append(('stop',i)),destroy=lambda i=i:calls.append(('destroy',i))) for i in range(3)]
    assert stop_and_destroy_sensors(actors)==[]
    assert calls==[('stop',0),('stop',1),('stop',2),('destroy',2),('destroy',1),('destroy',0)]


def test_cleanup_ticks_only_after_log_closed_and_sensors_before_background():
    calls=[]
    settings=S(synchronous_mode=True,fixed_delta_seconds=.05)
    world=S(tick=lambda timeout:calls.append('tick'),get_settings=lambda:settings,
            apply_settings=lambda settings:calls.append('async'))
    report=teardown_episode(world,S(is_alive=True,destroy=lambda:calls.append('ego')),
        S(destroy=lambda:calls.append('model')),S(stop=lambda:calls.append('stop'),close=lambda:calls.append('sensors')),
        S(close=lambda:calls.append('background')),S(close=lambda summary:calls.append('logger')),
        S(set_synchronous_mode=lambda mode:calls.append('tm')),{'ticks':20})
    assert calls==['stop','logger','model','sensors','tick','tick','background','ego','tick','tm','async']
    assert not report['errors'] and report['post_scoring_ticks']==3
    assert settings.synchronous_mode is False


def test_cleanup_failure_still_attempts_remaining_actors_and_async():
    calls=[]
    def fail():raise RuntimeError('disconnected')
    world=S(tick=lambda timeout:fail(),get_settings=lambda:S(),apply_settings=lambda settings:calls.append('async'))
    result=teardown_episode(world,None,None,S(stop=fail,close=lambda:calls.append('sensors')),
        S(close=lambda:calls.append('background')),None,S(set_synchronous_mode=lambda mode:None),{})
    assert calls==['sensors','background','async']
    assert len(result['errors'])==4


def test_health_requires_three_consecutive_failures_and_resets():
    window=HealthWindow()
    assert not window.update(False)
    assert not window.update(False)
    assert not window.update(True)
    assert not window.update(False)
    assert not window.update(False)
    assert window.update(False)


def test_shutdown_drains_descendants_even_after_owned_leader_exits(tmp_path):
    """Real CPU-only process tree: mirrors a detached scenario/crash helper."""
    import subprocess
    import sys
    import time
    from pathlib import Path
    from rtb_native.simulator import close_owned_process_group, group_members
    marker=tmp_path/'child.pid'
    code="import subprocess,sys; p=subprocess.Popen([sys.executable,'-c','import time; time.sleep(60)']); open(sys.argv[1],'w').write(str(p.pid))"
    process=subprocess.Popen([sys.executable,'-c',code,str(marker)],start_new_session=True)
    process.wait(timeout=5.)
    try:
        assert marker.exists() and group_members(process.pid)
        close_owned_process_group(process,dict(pid=process.pid,start_ticks='leader already reaped'))
        assert not group_members(process.pid)
    finally:
        if group_members(process.pid):
            import os,signal
            os.killpg(process.pid,signal.SIGKILL)


def test_shutdown_refuses_changed_live_leader_identity():
    import os
    import pytest
    from rtb_native.simulator import close_owned_process_group
    with pytest.raises(RuntimeError,match='identity changed'):
        close_owned_process_group(S(pid=os.getpid(),poll=lambda:None),dict(pid=os.getpid(),start_ticks='wrong'))
