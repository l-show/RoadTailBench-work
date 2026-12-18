"""Common scene physics and attempt-specific TM ports, without a simulator."""
import ast
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as S

import pytest

from rtb_native.background import prepare_source
from rtb_native.expert_worker import prepare_expert_source

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize('prepare,ready,port_name', [
    (prepare_source, '_rtb_native_ready', '_rtb_native_tm_port'),
    (prepare_expert_source, '_rtb_expert_ready', '_rtb_expert_tm_port'),
])
def test_both_hosts_redirect_autopilot_in_main_and_helpers(tmp_path, prepare, ready, port_name):
    source = tmp_path/'scene.py'
    source.write_text('''def spawn():
    npc.set_autopilot(False)
def main():
    spawn()
    npc.set_autopilot(True, 8000)
    npc.set_autopilot(enabled=False, port=8000)
    npc.set_autopilot(enabled=True, tm_port=8000)
    npc.set_autopilot()
    npc.apply_control('authored')
    while True:
        world.tick()
        break
''')
    calls = []
    actor = S(set_autopilot=lambda enabled=True, tm_port=8000: calls.append((enabled, tm_port)),
              apply_control=lambda control: calls.append(control))
    namespace = dict(npc=actor, world=S(tick=lambda: None))
    namespace.update({ready: lambda: None, port_name: lambda: 11904,
        port_name.replace('_tm_port','_set_autopilot'):lambda actor,enabled:actor.set_autopilot(enabled,11904)})
    exec(compile(prepare(source), str(source), 'exec'), namespace)
    namespace['main']()
    assert calls == [(False, 11904), (True, 11904), (False, 11904),
                     (True, 11904), (True, 11904), 'authored']


def test_rtb103_physical_friction_creation_survives_current_generation(monkeypatch):
    folder = ROOT/'RoadTailBench/scripts'
    monkeypatch.syspath_prepend(str(folder))
    spec = importlib.util.spec_from_file_location('rtb_scene_generation_test', folder/'sync_scene_variants.py')
    generator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(generator)
    source = generator.remove_visual_debug(generator.read_source(ROOT/'RoadTailBench/scenarios/RTB103.py'))
    deployed = (ROOT/'RoadTailBench/scene_ego/RTB103_scene_ego.py').read_text()
    for text in (source, deployed):
        tree = ast.parse(text)
        assignment = next(node for node in ast.walk(tree) if isinstance(node, ast.Assign)
                          and any(isinstance(t, ast.Name) and t.id == 'friction_actor' for t in node.targets))
        assert assignment.value.func.attr == 'spawn_friction_region'
        keywords = {keyword.arg: ast.unparse(keyword.value) for keyword in assignment.value.keywords}
        assert keywords == dict(world='world', bp_lib='bp_lib', center_loc='RAMP_FRICTION_TF',
                                friction='FRICTION_VALUE', extent='RAMP_FRICTION_EXTENT')


@pytest.mark.parametrize('prepare,ready', [
    (prepare_source, '_rtb_native_ready'),
    (prepare_expert_source, '_rtb_expert_ready'),
])
def test_scenario_behavior_timers_follow_simulation_not_inference_wall_time(tmp_path, prepare, ready):
    from rtb_native.scene_clock import scene_clock_namespace
    source = tmp_path/'scene.py'
    source.write_text('''import time
def main():
    before = time.time()
    while True:
        world.tick()
        time.sleep(100)
        elapsed.append(time.time() - before)
        break
''')
    world = S(now=15.)
    world.tick = lambda: setattr(world, 'now', world.now + .05)
    world.get_snapshot = lambda: S(timestamp=S(elapsed_seconds=world.now))
    elapsed = []
    namespace = dict(world=world, elapsed=elapsed, **{ready: lambda: None})
    namespace.update(scene_clock_namespace(world))
    exec(compile(prepare(source), str(source), 'exec'), namespace)
    namespace['main']()
    assert elapsed == pytest.approx([.05])


def test_all_sources_have_no_embedded_episode_duration_limit():
    for folder in ['scenarios', 'scene_ego', 'agent_ego']:
        for path in (ROOT/'RoadTailBench'/folder).glob('RTB*.py'):
            source = path.read_text(encoding='utf-8-sig')
            if source.startswith('wimport '):
                source = source[1:]
            tree = ast.parse(source)
            for node in ast.walk(tree):
                if isinstance(node, ast.Name):
                    assert node.id != 'SCENARIO_DURATION', path
                if isinstance(node, ast.If) and ast.unparse(node.test) == 'sim_time > 36.0':
                    assert not any(isinstance(child, ast.Break) for child in node.body), path


def test_traffic_manager_is_lazy_and_rejects_empty_native_map_without_crashing():
    from rtb_native.traffic import AttemptTraffic
    calls=[]
    manager=S(set_synchronous_mode=lambda enabled:calls.append(('sync',enabled)),shut_down=lambda:calls.append('close'))
    client=S(get_trafficmanager=lambda port:calls.append(('create',port)) or manager)
    world=S(get_map=lambda:S(generate_waypoints=lambda step:[]))
    traffic=AttemptTraffic(client,world,11904)
    actor=S(set_autopilot=lambda enabled,port:calls.append(('autopilot',enabled,port)))
    traffic.set_autopilot(actor,False)
    assert calls==[]
    with pytest.raises(RuntimeError,match='no Driving waypoints'):traffic.set_autopilot(actor,True)
    assert calls==[]
    world.get_map=lambda:S(generate_waypoints=lambda step:[1])
    traffic.set_autopilot(actor,True)
    traffic.set_autopilot(actor,False)
    traffic.close();traffic.close()
    assert calls==[('create',11904),('sync',True),('autopilot',True,11904),('autopilot',False,11904),'close']
