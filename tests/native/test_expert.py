"""Expert mode preserves authored controls and uses the canonical observers."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace as S

import pytest

from rtb_native.configuration import ROOT,BENCH,model_spec,EVALUATORS,LABELS
from rtb_native.expert_worker import prepare_expert_source,ExpertWorld,ExpertClient,ExpertFinished
from leaderboard.metrics.evaluator import evaluate_leaderboard


def test_all_expert_sources_compile_and_get_one_scoring_boundary():
    checked=0
    for source in sorted((BENCH/'scenarios').glob('RTB*.py')):
        tree=prepare_expert_source(source)
        compile(tree,str(source),'exec')
        hooks=[node for node in ast.walk(tree) if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='_rtb_expert_ready']
        assert len(hooks)==1,source.name
        checked+=1
    assert checked==100


def test_ast_executes_ego_and_background_controls_without_readonly_filter(tmp_path):
    source=tmp_path/'scenario.py'
    source.write_text('''import os
def main():
    ego.apply_control('authored throttle')
    ego.set_target_velocity('authored velocity')
    npc.apply_control('authored NPC')
    for i in range(3): world.tick()
    while True:
        world.tick()
        os._exit(0)
''')
    calls=[]
    actor=S(apply_control=lambda c:calls.append(c),set_target_velocity=lambda c:calls.append(c))
    namespace=dict(ego=actor,npc=actor,world=S(tick=lambda:calls.append('tick')),
        _rtb_expert_ready=lambda:calls.append('ready'),_rtb_expert_exit=lambda code:(_ for _ in ()).throw(ExpertFinished()))
    exec(compile(prepare_expert_source(source),str(source),'exec'),namespace)
    with pytest.raises(ExpertFinished):namespace['main']()
    assert calls==['authored throttle','authored velocity','authored NPC','tick','tick','tick','ready','tick']


def test_expert_autopilot_calls_use_attempt_tm_port_even_when_disabling(tmp_path):
    source=tmp_path/'scenario.py'
    source.write_text('''def main():
    ego.set_autopilot(False, 8000)
    npc.set_autopilot(True)
    npc.set_autopilot(enabled=True, port=8000)
    while True:
        world.tick()
        break
''')
    calls=[]
    actor=S(set_autopilot=lambda enabled,port:calls.append((enabled,port)))
    namespace=dict(ego=actor,npc=actor,world=S(tick=lambda:None),_rtb_expert_ready=lambda:None,
        _rtb_expert_tm_port=lambda:16004,
        _rtb_expert_set_autopilot=lambda actor,enabled:actor.set_autopilot(enabled,16004))
    exec(compile(prepare_expert_source(source),str(source),'exec'),namespace)
    namespace['main']()
    assert calls==[(False,16004),(True,16004),(True,16004)]


def test_expert_tick_samples_only_main_loop_and_preserves_actual_controls(tmp_path,monkeypatch):
    ticks=[];logged=[]
    ego=S(id=42,is_alive=True,get_control=lambda:'actual script control',get_location=lambda:S(x=0.,y=0.))
    world=S(tick=lambda *a,**kw:ticks.append(1) or len(ticks),
        get_snapshot=lambda:S(frame=len(ticks),find=lambda actor_id:ego,
                              timestamp=S(elapsed_seconds=len(ticks)*.05)))
    view=ExpertWorld(world,dict(scenario_id='RTB007',ego_end=dict(location=dict(x=100.,y=0.))),tmp_path,None)
    view.ego=ego;view.logger=S(log_tick=lambda *a,**kw:logged.append(a));view.saw_ego=True
    monkeypatch.setenv('RTB_FOLLOW_EGO','0');monkeypatch.setenv('HQJ_DIAGNOSTIC_TICKS','2')
    view.tick();view.tick();assert not logged
    assert view.preparation_ticks==2
    view.ready();view.tick()
    with pytest.raises(ExpertFinished):view.tick()
    assert len(logged)==2 and logged[0][2]=='actual script control'
    assert view.status=='diagnostic' and view.reason=='diagnostic_window'
    assert len(ticks)==4


def test_expert_uses_same_evaluator_but_explicit_expert_completion_policy():
    frames=[dict(frame=1,time=0.,collisions=[],ego=dict(location=[0.,0.,0.]))]
    cfg=dict(ego_mode='scene_ego',runtime_framework='RoadTailBench native',reference_trajectory=[[0,0],[100,0]],
        runtime_summary=dict(status='completed',termination_reason='ego_destroyed'))
    result=evaluate_leaderboard(frames,cfg)
    assert result['ego_mode']=='scene_ego' and result['metrics']['route_completion']['score']==1.
    assert result['evaluation_schema_version']=='roadtailbench.metrics.v4'
    model=evaluate_leaderboard(frames,dict(cfg,ego_mode='agent_ego'))
    assert model['metrics']['route_completion']['score']==0.
    assert len(LABELS)==6 and len(EVALUATORS)==7
    assert model_spec('expert_replay',Path('/tmp/no-output'))['inference_required'] is False


def test_expert_connection_redirects_tm_and_tick_not_control(tmp_path,monkeypatch):
    calls=[]
    view=S(tick=lambda:calls.append('tick'))
    raw=S(get_trafficmanager=lambda port:calls.append(port) or 'tm',
          apply_batch_sync=lambda commands,tick:calls.append((commands,tick)) or 'result')
    monkeypatch.setenv('RTB_TM_PORT','14504')
    view.attempt_traffic=S(get=lambda:raw.get_trafficmanager(14504))
    client=ExpertClient(raw,view)
    assert client.get_world() is view
    assert client.get_trafficmanager(8000)=='tm'
    assert client.apply_batch_sync(['raw authored control command'],True)=='result'
    assert calls==[14504,(['raw authored control command'],False),'tick']


def test_expert_cleanup_stops_callbacks_and_tm_before_authored_destroy(tmp_path):
    calls=[]
    view=ExpertWorld(S(),dict(),tmp_path,None)
    view.telemetry=S(finished=S(set=lambda:calls.append('observer_stop')),
                     thread=S(join=lambda timeout:calls.append('observer_join')))
    view.logger=S(_collision_sensor=S(is_alive=True,stop=lambda:calls.append('collision_stop')))
    view.traffic_manager=S(shut_down=lambda:calls.append('tm_shutdown'))
    view.prepare_cleanup();view.prepare_cleanup()
    assert calls==['observer_stop','observer_join','collision_stop','tm_shutdown']
    assert view.traffic_manager is None


def test_cleanup_hook_precedes_script_finally_actor_destruction(tmp_path):
    source=tmp_path/'scenario.py'
    source.write_text('''def main():
    try:
        while True:
            world.tick()
            break
    finally:
        actor.destroy()
''')
    calls=[]
    namespace=dict(world=S(tick=lambda:calls.append('tick')),
                   actor=S(destroy=lambda:calls.append('destroy')),
                   _rtb_expert_ready=lambda:calls.append('ready'),
                   _rtb_expert_before_cleanup=lambda:calls.append('fence'))
    exec(compile(prepare_expert_source(source),str(source),'exec'),namespace)
    namespace['main']()
    assert calls==['ready','tick','fence','destroy']


def test_080_early_finish_fences_callbacks_before_destroying_actors():
    source=BENCH/'scenarios/RTB080.py'
    tree=prepare_expert_source(source)
    function=next(node for node in tree.body if isinstance(node,ast.FunctionDef) and node.name=='finish_scene')
    calls=[]
    settings=S()
    world=S(get_settings=lambda:settings,apply_settings=lambda value:calls.append('world_settings'))
    namespace=dict(_rtb_expert_before_cleanup=lambda:calls.append('fence'),
        destroy_scene_actors=lambda actors:calls.append('destroy'))
    exec(compile(ast.Module(body=[function],type_ignores=[]),str(source),'exec'),namespace)
    with pytest.raises(SystemExit):namespace['finish_scene'](world,None,[])
    assert calls==['fence','destroy','world_settings']


def test_expert_scene_cannot_override_evaluator_fixed_clock(tmp_path):
    applied = []
    world = S(apply_settings=lambda settings: applied.append(settings),
              get_settings=lambda: 'owned clock')
    view = ExpertWorld(world, {}, tmp_path, None)
    requested = S(synchronous_mode=True, fixed_delta_seconds=.1)
    view.apply_settings(requested)
    assert applied[0].synchronous_mode is True
    assert applied[0].fixed_delta_seconds == .05
    view.saw_ego = True
    assert view.apply_settings(S(synchronous_mode=False, fixed_delta_seconds=None)) == 'owned clock'
    assert len(applied) == 1


class BirthWorld:
    def __init__(self, appear=True):
        self.frames=0
        self.present=False
        self.registered=True
        self.appear=appear
        self.alive_reads=0
        owner=self
        class Ego:
            id=47
            @property
            def is_alive(self):
                owner.alive_reads+=1
                # CARLA's snapshot-backed flag is unreliable before snapshot.
                return owner.present
            def get_control(self):return 'authored control'
            def get_location(self):return S(x=0.,y=0.)
        self.ego=Ego()
    def get_actor(self,actor_id):
        assert actor_id==47
        return self.ego if self.registered else None
    def get_snapshot(self):
        present=self.present
        return S(frame=self.frames,find=lambda actor_id:self.ego if present else None,
                 timestamp=S(elapsed_seconds=self.frames*.05))
    def tick(self):
        self.frames+=1
        self.present=self.appear
        return self.frames


def birth_view(tmp_path, monkeypatch, appear=True):
    world=BirthWorld(appear)
    view=ExpertWorld(world,dict(ego_end=dict(location=dict(x=100.,y=0.))),tmp_path,None)
    view.ego=world.ego
    view.saw_ego=True
    view.logger=S(log_tick=lambda *a,**kw:None)
    monkeypatch.setenv('RTB_FOLLOW_EGO','0')
    monkeypatch.setenv('HQJ_DIAGNOSTIC_TICKS','0')
    return view,world


@pytest.mark.parametrize('scoring',[False,True])
def test_newborn_ego_uses_registered_identity_until_exact_first_authored_tick(tmp_path,monkeypatch,scoring):
    view,world=birth_view(tmp_path,monkeypatch)
    view.scoring=scoring
    assert view.tick()==1
    assert world.frames==1 and world.alive_reads==1
    assert view.ticks==int(scoring) and view.preparation_ticks==int(not scoring)
    audit=json.loads((tmp_path/'expert_actor_presence.json').read_text())
    assert audit['registered_before_first_snapshot'] is True
    assert audit['registration_snapshot_frame']==0 and audit['first_snapshot_frame']==1
    assert audit['actor_id']==47 and view.ego_snapshot_seen


@pytest.mark.parametrize('after_tick',[False,True])
def test_actual_destroy_after_first_snapshot_still_ends_without_scoring_dead_actor(tmp_path,monkeypatch,after_tick):
    view,world=birth_view(tmp_path,monkeypatch)
    view.scoring=True
    view.tick()
    if after_tick:world.appear=False
    else:world.present=False
    # Registry caching must not resurrect an actor already seen then destroyed.
    assert world.get_actor(47) is not None
    with pytest.raises(ExpertFinished):view.tick()
    assert view.reason=='ego_destroyed'
    assert world.frames==1+int(after_tick) and view.ticks==1


@pytest.mark.parametrize('registered,appear,frames,message',[
    (False,True,0,'actor registry'),(True,False,1,'first physics snapshot')])
def test_missing_spawn_is_explicit_error_without_retry_ticks(tmp_path,monkeypatch,registered,appear,frames,message):
    view,world=birth_view(tmp_path,monkeypatch,appear)
    world.registered=registered
    with pytest.raises(RuntimeError,match=message):view.tick()
    assert world.frames==frames and view.ticks==0 and world.alive_reads==0
