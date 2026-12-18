"""Native runtime ownership/synchronization tests; no simulator required."""
import ast
import json
from pathlib import Path
import sys
from types import SimpleNamespace as S

import pytest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from rtb_native.sensors import FrameBuffer,sensor_attributes,LIDAR_PROFILE
from rtb_native.contracts import EpisodeLimits,StallMonitor,validate_control
from rtb_native.background import ScenarioWorld,ScenarioClient,prepare_source,ReadOnlyActor
from rtb_native.navigation import route_samples,route_progress


def test_frame_buffer_rejects_cross_frame_mixture_and_duplicates():
    with pytest.raises(ValueError):FrameBuffer(['camera','camera'])
    buffer=FrameBuffer(['camera','imu'])
    buffer.push('camera',7,'image')
    buffer.push('imu',8,'wrong-frame')
    with pytest.raises(TimeoutError,match='imu'):buffer.read(7,timeout=.001)
    buffer.push('imu',7,'measurement')
    assert buffer.read(7)=={'camera':(7,'image'),'imu':(7,'measurement')}
    with pytest.raises(KeyError):buffer.push('unknown',9,None)


def test_actor_spawn_ownership_and_control_protection():
    calls=[]
    ego=S(id=1,is_alive=True,apply_control=lambda *a:calls.append('ego control'))
    def blueprint(kind,role=''):
        return S(id=kind,has_attribute=lambda k:k=='role_name',get_attribute=lambda k:role)
    native=S(get_blueprint_library=lambda:None,spawn_actor=lambda *a,**k:S(id=2,is_alive=True),
             get_settings=lambda:S(synchronous_mode=True))
    view=ScenarioWorld(native,ego,{'ego_type_id':'vehicle.audi','ego_start':{'location':{'x':0,'y':0}}},lambda e:None)
    transform=S(location=S(x=0,y=0))
    actor=view.spawn_actor(blueprint('vehicle.audi','ego'),transform)
    actor.apply_control('bad');actor.destroy();actor.set_target_velocity('bad')
    assert calls==[] and actor.id is ego
    npc=view.spawn_actor(blueprint('vehicle.other'),transform)
    assert npc.id==2 and set(view.owned)=={2}
    assert view.apply_settings('disable synchrony').synchronous_mode is True


def test_stall_window_and_control_validation_are_not_model_overrides():
    monitor=StallMonitor(EpisodeLimits())
    assert not monitor.update(4,(0,0),0)
    assert not monitor.update(5,(0,0),0)
    assert not monitor.update(12.9,(0.1,0),0)
    assert monitor.update(13,(0.1,0),0)
    assert not monitor.update(14,(0.1,0),1.)
    control=S(steer=.2,throttle=.3,brake=.4)
    assert validate_control(control) is control
    with pytest.raises(ValueError):validate_control(S(steer=float('nan'),throttle=0,brake=0))
    with pytest.raises(ValueError):validate_control(S(steer=0,throttle=2,brake=0))


def test_all_108_background_entries_can_be_prepared_without_rewriting_sources():
    checked=0
    for p in (ROOT/'RoadTailBench/metadata').glob('RTB*.json'):
        source=ROOT/'RoadTailBench/scene_ego'/(p.stem.rstrip('E')+'_scene_ego.py')
        tree=prepare_source(source)
        compile(tree,str(source),'exec')
        assert any(isinstance(n,ast.Name) and n.id=='_rtb_native_ready' for n in ast.walk(tree))
        checked+=1
    assert checked==108


def test_stall_window_restarts_after_slow_progress_then_detects_stop():
    monitor=StallMonitor(EpisodeLimits())
    assert not monitor.update(5,(0,0),.1)
    assert not monitor.update(10,(.5,0),.1)
    assert not monitor.update(13,(.51,0),0)
    assert not monitor.update(17.99,(.51,0),0)
    assert monitor.update(18,(.51,0),0)
    # Continuous creeping over the progress threshold must never be stalled.
    monitor=StallMonitor(EpisodeLimits())
    for frame in range(1000):
        assert not monitor.update(5+frame*.05,(frame*.005,0),.1)


def test_native_source_does_not_import_legacy_evaluation_modules():
    # Native source is new; compatibility aliases are API vocabulary, not a
    # copied legacy runtime. Import-origin checks additionally execute per model.
    for source in (ROOT/'rtb_native').glob('*.py'):
        for node in ast.walk(ast.parse(source.read_text())):
            if isinstance(node,ast.ImportFrom):
                assert not (node.module or '').startswith(('srunner','leaderboard.leaderboard_evaluator','leaderboard.scenarios'))
    config=(ROOT/'rtb_native/configuration.py').read_text()
    assert "FRAMEWORK/" not in config


def test_navigation_progress_and_endpoints():
    def point(x,y):return (S(location=S(x=x,y=y,z=0)),4)
    route=[point(0,0),point(5,0),point(10,0)]
    assert route_samples(route,4)==[0,2]
    assert route_progress(S(x=7,y=1),route)==(7.,10.)


def test_gps_contract_matches_map_reference_and_world_metres():
    import math
    from rtb_native.navigation import world_to_gps
    location=S(x=123.,y=-87.,z=4.)
    gps=world_to_gps(location,42.,2.)
    scale=math.cos(math.radians(42.));radius=6378137.
    x=math.radians(gps['lon']-2.)*radius*scale
    y=radius*scale*(math.log(math.tan(math.radians(66.)))-math.log(math.tan(math.radians((90.+gps['lat'])/2.))))
    assert x==pytest.approx(location.x,abs=1e-6)
    assert y==pytest.approx(location.y,abs=1e-6)


def test_native_registration_keeps_existing_model_sensor_control_settings():
    from rtb_native.configuration import model_spec
    registrations=ROOT/'config/baselines'
    paths=list(registrations.glob('*.json'))
    assert len(paths)==6
    for path in paths:
        source=json.loads(path.read_text().replace('${WORKSPACE}',str(ROOT)))
        actual=model_spec(path.stem,Path('/tmp/plan'))
        # Registration values are inputs; the expected contract is independent
        # of the compatibility alias, which now forwards to this same function.
        for key,value in source.items():
            if key not in ('name','entry_file','agent_config','env'):
                assert actual[key]==value,(path.stem,key)
        assert actual['name']==path.stem
        assert actual['env']=={k:v for k,v in source.get('env',{}).items()
                               if k not in ('SAVE_PATH','ROUTES','RTB_ADS_OUTPUT_DIR')}
        if path.stem in ('uniad','vad_b2d','sparsedrive_v2'):
            expected=source['agent_config'].split('+')[:2]+['plan']
            if path.stem=='sparsedrive_v2':expected+=['0']
            assert actual['agent_config']=='+'.join(expected)
        elif 'agent_config' in source:
            assert actual['agent_config']==source['agent_config']


def test_preserved_navigation_endpoints_match_frozen_contract():
    definitions=json.loads((ROOT/'config/native_scenes.json').read_text())['scenes']
    expected=json.loads((ROOT/'tests/fixtures/navigation_endpoints.json').read_text())
    assert len(definitions)==108
    assert set(definitions)==set(expected)
    for scene,value in definitions.items():
        metadata=json.loads((ROOT/'RoadTailBench/metadata'/(scene+'.json')).read_text())
        assert value['town']==metadata['town']==expected[scene]['town']
        assert value['navigation_endpoints']==expected[scene]['navigation_endpoints']


def test_sampling_preserves_deployed_adapter_contract_for_command_changes():
    from enum import Enum
    class Option(Enum):
        LANEFOLLOW=4;LEFT=1;RIGHT=2;CHANGELANELEFT=5;CHANGELANERIGHT=6
    expected=json.loads((ROOT/'tests/fixtures/route_sampling.json').read_text())
    route=[]
    for i in range(180):
        command=Option.LANEFOLLOW if i<25 or i>=90 else (Option.CHANGELANELEFT if i<40 else Option.RIGHT)
        route.append((S(location=S(x=i*1.01,y=0.,z=0.)),command))
    for spacing in (1,2,10,50):
        assert route_samples(route,spacing)==expected[str(spacing)]
    assert route_samples([],1)==[]
    assert route_samples(route[:1],1)==[0]


def test_speedometer_preserves_numpy_scalar_expected_by_native_model_pid():
    from rtb_native.sensors import SensorRig
    ego=S(get_transform=lambda:S(get_forward_vector=lambda:S(x=1.,y=0.,z=0.)),
          get_velocity=lambda:S(x=2.,y=3.,z=0.))
    rig=object.__new__(SensorRig)
    rig.ego=ego;rig.world=None;rig.failures=[];rig.pseudo=[{'type':'sensor.speedometer','id':'speed'}]
    rig.buffer=FrameBuffer(['speed']);rig.timeout=.01
    speed=rig.read(9)['speed'][1]['speed']
    import numpy as np
    assert float(speed.astype(np.float64))==2.


def test_native_queue_records_the_command_actually_spawned():
    from rtb_batch import child_command
    options=dict(cpu_threads=4,wall_timeout=60,diagnostic_ticks=20,
                 min_free_memory_mib=0,max_used_memory_mib=0,min_disk_free_gib=0)
    command=child_command(ROOT,dict(gpu_uuid='GPU-test',port=11800),
                          dict(model='uniad',scene='RTB099'),options,Path('/tmp/report.json'))
    assert command[2]==str(ROOT/'tools/rtb_native.py')
    assert command[3:6]==['run','--model','uniad']


def test_simulator_close_only_signals_its_verified_child(tmp_path,monkeypatch):
    monkeypatch.setattr("rtb_native.simulator.system_config",lambda:{})
    import rtb_native.simulator as simulator
    calls=[]
    host=simulator.Simulator(tmp_path,0,11800)
    host.record={'pid':1,'start_ticks':'test'}
    host.process=S(pid=1,poll=lambda:None,wait=lambda timeout=None:calls.append('wait'))
    host.runtime.joinpath('carla').mkdir()
    monkeypatch.setattr(simulator,'group_members',lambda pid:[pid] if not calls else [])
    monkeypatch.setattr(simulator.os,'killpg',lambda pid,sig:calls.append('terminate'))
    monkeypatch.setattr(simulator,'check_ports',lambda port,**kwargs:None)
    monkeypatch.setattr(simulator,'alive',lambda record:False)
    with pytest.raises(RuntimeError,match='identity'):host.close()
    assert calls==[]
    monkeypatch.setattr(simulator,'alive',lambda record:True)
    host.close()
    assert calls==['terminate','wait']
    assert json.loads((tmp_path/'carla/shutdown.json').read_text())['ports_released']


@pytest.mark.skipif(not (ROOT/"config/system.json").exists(), reason="Requires configured model environments")
def test_native_environment_contains_no_legacy_runtime_search_path():
    from rtb_native.configuration import model_spec,environment,LABELS
    for model in LABELS:
        spec=model_spec(model,Path('/tmp/native_env_contract'))
        python,env=environment(model,spec,'')
        paths=json.loads(env['RTB_PYTHON_PATHS'])
        assert not any('/third_party/' in p for p in paths)
        assert not any(p.endswith('/leaderboard') or p.endswith('/scenario_runner') for p in paths)


def test_authored_terminal_messages_do_not_treat_generic_cleanup_as_goal():
    import io
    from rtb_native.background import TerminalEvidence
    stream=io.StringIO();capture=TerminalEvidence(stream)
    capture.write('Cleanup done.\n');assert capture.evidence is None
    capture.write('Ego reached trajectory end');capture.write('point; cleaning all scene actors.\n')
    assert capture.evidence['reason']=='ego_reached_goal'
    capture.write('ERROR: failed to destroy actor 14\n')
    assert capture.evidence['reason']=='ego_reached_goal'
    capture.write('Ego was destroyed out of bounds\n')
    assert capture.evidence['reason']=='ego_out_of_bounds'
