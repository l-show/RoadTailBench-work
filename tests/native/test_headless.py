"""Headless mode contracts and truthful startup/terminal diagnostics."""
import json
from pathlib import Path
from types import SimpleNamespace as S

import pytest

from rtb_native.progress import resolve_render_mode, TerminalProgress
from rtb_native.telemetry import atomic_json


def test_prepared_world_reused_and_no_mode_can_hot_load():
    from rtb_native.navigation import scene_world
    calls=[]
    current=S(get_map=lambda:S(name='/Game/Carla/Maps/RTB006'),get_actors=lambda:[])
    client=S(load_world=lambda *a,**k:calls.append('load'))
    assert scene_world(client,current,'RTB006',False) is current
    assert not calls
    assert scene_world(client,current,'RTB006',True) is current
    for existing in (True,False):
        with pytest.raises(RuntimeError,match='map mismatch'):scene_world(client,current,'RTB007',existing)
    assert not calls


def test_existing_world_with_leftover_sensors_refused_without_destroying():
    from rtb_native.navigation import scene_world
    current=S(get_map=lambda:S(name='RTB004'),get_actors=lambda:[S(id=42,type_id='sensor.camera.rgb')])
    with pytest.raises(RuntimeError,match='dynamic actors/sensors'):scene_world(None,current,'RTB004',True)


def test_camera_models_cannot_silently_disable_sensor_rendering():
    assert resolve_render_mode('expert_replay') == 'no-rendering'
    assert resolve_render_mode('expert_replay', existing=True) == 'offscreen'
    assert resolve_render_mode('transfuser_garage') == 'offscreen'
    assert resolve_render_mode('expert_replay', 'offscreen') == 'offscreen'
    with pytest.raises(ValueError, match='Camera'):
        resolve_render_mode('transfuser_garage', 'no-rendering')
    with pytest.raises(ValueError, match='owned'):
        resolve_render_mode('expert_replay', 'no-rendering', True)
    with pytest.raises(ValueError, match='Unknown'):
        resolve_render_mode('expert_replay', 'unknown')


def test_terminal_reports_speed_or_startup_without_simulator_calls(tmp_path, capsys):
    atomic_json(tmp_path/'live_state.json', dict(phase='simulator_starting', startup_detail='Building textures'))
    progress=TerminalProgress(tmp_path, 'RTB001')
    progress.update()
    assert 'Building textures' in capsys.readouterr().out
    progress.next_update=0.
    atomic_json(tmp_path/'live_state.json', dict(phase='evaluating', speed_kmh=32.5, frame=42, throttle=.3))
    progress.update()
    text=capsys.readouterr().out
    assert '32.50 km/h' in text and 'frame=42' in text


def test_simulator_cache_reused_and_nullrhi_confined_to_expert_mode(tmp_path, monkeypatch):
    import rtb_native.simulator as module
    monkeypatch.setattr(module, 'ROOT', tmp_path)
    monkeypatch.setattr(module, 'system_config', lambda:dict(ue_editor='/test/Engine/Binaries/Linux/UE4Editor',carla_project='/test/CarlaUE4.uproject'))
    monkeypatch.setattr(module, 'check_simulator_project', lambda system: None)
    monkeypatch.setattr(module, 'simulator_environment', lambda system: {})
    monkeypatch.setattr(module.subprocess, 'Popen', lambda *args, **kwargs: S(pid=123))
    original=Path.read_text
    def read(path, *args, **kwargs):
        if str(path)=='/proc/123/stat':return '123 (UE4Editor) S '+' '.join(['0']*18+['456'])
        return original(path, *args, **kwargs)
    monkeypatch.setattr(Path, 'read_text', read)
    hosts=[]
    for index, mode in enumerate(('offscreen', 'offscreen', 'no-rendering','windowed')):
        runtime=tmp_path/str(index);runtime.mkdir()
        for name in ('Engine.ini', 'DefaultEngine.ini'):
            (runtime/name).write_text('[RTBValidationDDC]\nPath="'+str(runtime/'DDC')+'"\nExistingReadOnly="${ENGINE_DDC}"\nPluginPath="${CARLA_PROJECT_DIR}/Plugins/Carla"\n')
        host=module.Simulator(runtime, 0, 15800)
        host.system=dict(ue_editor='/test/Engine/Binaries/Linux/UE4Editor',carla_project='/external/CarlaUE4.uproject',boot_map='RTB106')
        host.render_mode=mode
        host.start();hosts.append(host)
    assert hosts[0].record['derived_data_cache']==hosts[1].record['derived_data_cache']
    assert hosts[0].record['derived_data_cache']!=hosts[2].record['derived_data_cache']
    assert '-vulkan' in hosts[0].record['command']
    assert '-norhithread' in hosts[0].record['command']
    assert '-norenderthread' not in hosts[0].record['command']
    assert '-nullrhi' in hosts[2].record['command'] and '-vulkan' not in hosts[2].record['command']
    assert 'r.GenerateMeshDistanceFields=False' in (hosts[2].runtime/'carla/DefaultEngine.ini').read_text()
    config=(hosts[0].runtime/'carla/DefaultEngine.ini').read_text()
    assert '/test/Engine/DerivedDataCache' in config and '${ENGINE_DDC}' not in config
    assert '/external/Plugins/Carla' in config and '${CARLA_PROJECT_DIR}' not in config
    assert 'r.GenerateMeshDistanceFields=False' not in config
    assert 'r.OneFrameThreadLag=0' in config and 'r.RHICmdBypass=1' in config
    command=hosts[3].record['command']
    assert '-windowed' in command and '-RenderOffScreen' not in command and '-nullrhi' not in command
    assert command[2]=='/Game/Carla/Maps/RTB106'
    assert resolve_render_mode('expert_replay',windowed=True)=='windowed'
    with pytest.raises(ValueError):resolve_render_mode('expert_replay',existing=True,windowed=True)


def test_fatal_renderer_signal_detected_even_if_crash_handler_keeps_process_alive(tmp_path, monkeypatch):
    monkeypatch.setattr("rtb_native.simulator.system_config",lambda:{})
    from rtb_native.simulator import Simulator
    folder=tmp_path/'carla';folder.mkdir()
    host=Simulator(tmp_path,0,15800)
    (folder/'stdout.log').write_text('Building textures\n')
    assert not host.failure_detail()
    (folder/'stdout.log').write_text('Signal 11 caught.\nUnhandled Exception: SIGSEGV\n')
    assert 'SIGSEGV' in host.failure_detail()


def test_expert_telemetry_uses_independent_real_client_despite_script_redirect(tmp_path,monkeypatch):
    import sys
    import time
    from rtb_native.telemetry import EgoTelemetry
    calls=[]
    actor=S(is_alive=True,get_transform=lambda:S(location=S(x=1.,y=2.,z=3.),rotation=S(yaw=0.)),
        get_velocity=lambda:S(x=2.,y=0.,z=0.),get_control=lambda:S(throttle=.1,brake=0.,steer=0.))
    snapshot=S(frame=42,find=lambda identity:object(),timestamp=S(elapsed_seconds=2.1))
    raw=S(set_timeout=lambda seconds:calls.append(seconds),get_world=lambda:S(
        get_actor=lambda identity:actor,get_snapshot=lambda:snapshot))
    def redirected(*args):raise AssertionError('Must not use redirected expert client')
    monkeypatch.setitem(sys.modules,'carla',S(Client=redirected))
    observer=EgoTelemetry(tmp_path,'127.0.0.1',15800,7,client_factory=lambda *args:raw)
    observer.start()
    try:
        deadline=time.monotonic()+2.
        while not observer.latest and time.monotonic()<deadline:time.sleep(.01)
        assert observer.latest['speed_kmh']==7.2
        assert calls==[2.]
    finally:observer.close('completed','ego_reached_goal')
