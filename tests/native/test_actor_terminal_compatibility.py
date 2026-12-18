"""CARLA attachment boundary and reviewed expert-ego lifecycle isolation."""
import ast
from pathlib import Path
from types import SimpleNamespace as S

import pytest

from rtb_native.background import ScenarioWorld, ReadOnlyActor, prepare_source
from rtb_native.expert_worker import prepare_expert_source

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize('method', ['spawn_actor', 'try_spawn_actor'])
@pytest.mark.parametrize('keyword', [False, True])
@pytest.mark.parametrize('wrapped', [False, True])
def test_attachment_receives_native_actor_and_preserves_protection(method, keyword, wrapped):
    calls = []
    ego = S(id=1, is_alive=True, apply_control=lambda value: calls.append('ego controlled'),
            destroy=lambda: calls.append('ego destroyed'))
    prop = S(id=2, is_alive=True, destroy=lambda: calls.append('prop destroyed'))
    def spawn(blueprint, transform, *args, **kwargs):
        attached = kwargs['attach_to'] if keyword else args[0]
        # Model the C++ binding's identity/type boundary.
        assert attached is ego
        assert (kwargs['attachment_type'] if keyword else args[1]) == 'rigid'
        return prop
    native = S(**{method: spawn})
    view = ScenarioWorld(native, ego, {'ego_type_id': 'vehicle.ego',
        'ego_start': {'location': {'x': 0, 'y': 0}}}, lambda event: None)
    blueprint = S(id='static.prop.shoppingbag', has_attribute=lambda name: False)
    transform = S(location=S(x=0, y=0))
    attached = view.ego_view if wrapped else ego
    if keyword:
        result = getattr(view, method)(blueprint, transform, attach_to=attached, attachment_type='rigid')
    else:
        result = getattr(view, method)(blueprint, transform, attached, 'rigid')
    assert result is prop and view.owned == {2: prop}
    view.ego_view.apply_control('bad')
    view.ego_view.destroy()
    view.cleanup()
    assert calls == ['prop destroyed']


@pytest.mark.parametrize('scene,actor,trajectory,npc', [
    ('RTB026', 'impala', 'IMPALA_TRAJECTORY', 'tesla'),
    ('RTB078', 'v3', 'EGO_PATH', 'v1'),
])
def test_only_reviewed_ego_block_is_omitted_and_npc_behavior_is_identical(scene, actor, trajectory, npc):
    source = ROOT/'RoadTailBench/scene_ego'/(scene+'_scene_ego.py')
    original = ast.parse(source.read_text())
    hosted = prepare_source(source)
    def block(tree, name):
        return [node for node in ast.walk(tree) if isinstance(node, ast.If)
                and ast.dump(node.test) == ast.dump(ast.parse(
                    '%s and %s.is_alive' % (name, name), mode='eval').body)
                and any(isinstance(n, ast.Name) and n.id == trajectory for n in ast.walk(node))]
    assert block(original, actor) and not block(hosted, actor)
    # Full NPC block (including its own terminal behavior) must remain intact.
    before = [node for node in ast.walk(original) if isinstance(node, ast.If)
              and isinstance(node.test, ast.BoolOp) and ast.dump(node.test.values[0]) == ast.dump(ast.Name(npc, ast.Load()))]
    after = [node for node in ast.walk(hosted) if isinstance(node, ast.If)
             and isinstance(node.test, ast.BoolOp) and ast.dump(node.test.values[0]) == ast.dump(ast.Name(npc, ast.Load()))]
    assert before and [ast.dump(n) for n in before] == [ast.dump(n) for n in after]
    # Execute the unchanged authored ego block with read-only ego: it really
    # would terminate when its lookahead hits the last index / off-road is true.
    authored = block(original, actor)[0]
    env = {actor: ReadOnlyActor(S(is_alive=True)), 'actor_list': [],
           'impala_traj_idx': 1, 'IMPALA_TRAJECTORY': [0, 1],
           'carla': S(VehicleControl=lambda **kwargs: kwargs),
           'set_vehicle_lights': lambda actor: None,
           'is_near_xy': lambda *args, **kwargs: False, 'ego_end_xy': (0, 0)}
    if scene == 'RTB078':
        env[actor].actor.get_location = lambda: S(y=80)
        env.update(world=S(get_snapshot=lambda: S(timestamp=S(elapsed_seconds=1))),
            ego_stage='cruise', current_speeds={'ego': 35}, EGO_PATH=[0, 1],
            approach_speed=lambda *args: 35,
            get_target_from_trajectory=lambda *args, **kwargs: (None, False, True))
    function = ast.parse('def probe():\n    while True:\n        pass\n    return False\n')
    function.body[0].body[0].body = [authored, ast.Return(ast.Constant(False))]
    function.body[0].body[-1] = ast.Return(ast.Constant(True))
    assigned = sorted({n.id for n in ast.walk(authored) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)})
    function.body[0].body.insert(0, ast.Global(assigned))
    exec(compile(ast.fix_missing_locations(function), '<authored terminal probe>', 'exec'), env)
    assert env['probe']() == (True if scene == 'RTB026' else None)
    # Expert host retains these exact authored ego blocks.
    expert = prepare_expert_source(ROOT/'RoadTailBench/scenarios'/(scene+'.py'))
    assert block(expert, actor)


def test_reviewed_lifecycle_structure_change_fails_closed(tmp_path):
    source = tmp_path/'RTB026_scene_ego.py'
    source.write_text('def main():\n    while True:\n        world.tick()\n')
    with pytest.raises(ValueError, match='lifecycle block changed'):
        prepare_source(source)


def source_for(scene):return ROOT/'RoadTailBench/scene_ego'/(scene+'_scene_ego.py')


def test_019_keeps_trash_and_npc_but_delegates_ego_out_of_bounds():
    original=ast.parse(source_for('RTB019').read_text())
    hosted=prepare_source(source_for('RTB019'))
    def named_if(tree,test):
        return [n for n in ast.walk(tree) if isinstance(n,ast.If) and ast.dump(n.test)==ast.dump(ast.parse(test,mode='eval').body)]
    before=named_if(original,'ego_active and ego_vehicle.is_alive')
    assert len(before)==1 and not named_if(hosted,'ego_active and ego_vehicle.is_alive')
    calls=[]
    env=dict(ego_active=True,ego_vehicle=ReadOnlyActor(S(is_alive=True)),carla_map=None,
             check_and_handle_out_of_bounds=lambda *args:calls.append('ego road boundary') or True)
    exec(compile(ast.Module(body=before,type_ignores=[]),'<019 old ego branch>','exec'),env)
    assert env['ego_active'] is False and calls==['ego road boundary']
    for test in ['npc_active and npc_vehicle.is_alive','trash_state == 0 and ego_active and ego_vehicle.is_alive',
                 'not ego_active and not npc_active']:
        a,b=named_if(original,test),named_if(hosted,test)
        assert a and [ast.dump(n) for n in a]==[ast.dump(n) for n in b]
    expert=prepare_expert_source(ROOT/'RoadTailBench/scenarios/RTB019.py')
    assert named_if(expert,'ego_active and ego_vehicle.is_alive')


def pid_loop(tree):
    return next(n for n in ast.walk(tree) if isinstance(n,ast.For)
                and isinstance(n.target,ast.Name) and n.target.id=='v_data')


def test_080_skips_only_tagged_ego_and_executes_unchanged_npc_pid():
    original=pid_loop(ast.parse(source_for('RTB080').read_text()))
    hosted=pid_loop(prepare_source(source_for('RTB080')))
    assert [ast.dump(n) for n in original.body]==[ast.dump(n) for n in hosted.body[1:]]
    calls=[]
    actor=S(is_alive=True,get_transform=lambda:S(location='npc location'),
        get_velocity=lambda:S(x=1.,y=0.,z=0.),apply_control=lambda c:calls.append(('npc',c.throttle,c.steer)))
    npc=dict(actor=actor,trajectory=['npc route'],target_speed=40.,
        lon_pid=S(run_step=lambda target,speed:.6),lat_pid=S(run_step=lambda target,tf:.2))
    env=dict(active_pid_vehicles=[npc,dict(is_ego=True,actor=S())],math=__import__('math'),
        get_target_from_trajectory=lambda *a,**kw:'npc target',carla=S(VehicleControl=S))
    exec(compile(ast.fix_missing_locations(ast.Module(body=[hosted],type_ignores=[])), '<080 hosted PID>', 'exec'),env)
    assert calls==[('npc',.6,.2)]
    # The authored loop really exits the background on a missing lookahead,
    # even when its separate five-metre endpoint test says false.
    class PrematureExit(Exception):pass
    def finish(*args):calls.append('premature exit');raise PrematureExit()
    ego=S(is_alive=True,get_transform=lambda:S(location=S(x=0.,y=0.)),
          get_velocity=lambda:S(x=1.,y=0.,z=0.))
    env.update(active_pid_vehicles=[dict(is_ego=True,actor=ego,trajectory=['ego route'],stage='cruise',
        command_speed=60.,target_speed=60.)],is_near_path_end=lambda *a,**kw:False,
        world=S(get_snapshot=lambda:S(timestamp=S(elapsed_seconds=1.))),tm=None,actor_list=[],
        approach_speed=lambda *a:60.,get_target_from_trajectory=lambda *a,**kw:None,finish_scene=finish)
    with pytest.raises(PrematureExit):
        exec(compile(ast.Module(body=[original],type_ignores=[]),'<080 authored PID>','exec'),env)
    expert=pid_loop(prepare_expert_source(ROOT/'RoadTailBench/scenarios/RTB080.py'))
    assert any(isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='finish_scene' for n in ast.walk(expert))


@pytest.mark.parametrize('scene',['RTB019','RTB080'])
def test_new_lifecycle_review_source_change_fails_closed(tmp_path,scene):
    path=tmp_path/(scene+'_scene_ego.py')
    text=source_for(scene).read_text()
    text=text.replace('if ego_active and ego_vehicle.is_alive:', 'if ego_active and ego_vehicle.is_alive:\n                print("changed")') if scene=='RTB019' else text.replace('for v_data in reversed(active_pid_vehicles):','for v_data in reversed(active_pid_vehicles):\n                print("changed")')
    path.write_text(text)
    with pytest.raises(ValueError,match='lifecycle block changed'):prepare_source(path)
