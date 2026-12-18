"""Configurable goal contract: CPU-only runtime and canonical scoring tests."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace as S

import pytest

from rtb_native.goal import goal_config, observe_goal, validate_goal_tolerance
from rtb_native.expert_worker import ExpertWorld, ExpertFinished
from leaderboard.metrics.evaluator import evaluate_leaderboard
from leaderboard.metrics.scenario_pass_rate import review_saved_outcome

ROOT=Path(__file__).resolve().parents[2]


def config(tolerance=10., mode='agent_ego', reason='ego_reached_goal'):
    return dict(goal_config(tolerance),ego_mode=mode,runtime_framework='RoadTailBench native',
        ego_end=dict(location=dict(x=100.,y=0.)),reference_trajectory=[[0,0],[200,0]],
        runtime_summary=dict(status='completed',termination_reason=reason))


def frame(n,x,collisions=None):
    return dict(frame=n,time=n*.05,ego=dict(id=1,location=[x,0.,50.],velocity=[1.,0.,0.],
        control=dict(throttle=0.,brake=0.,steer=0.)),collisions=collisions or [],actors=[])


@pytest.mark.parametrize('bad',[0,-1,float('nan'),float('inf'),None,True,'bad',''])
def test_invalid_goal_radius_rejected(bad):
    with pytest.raises(ValueError):validate_goal_tolerance(bad)


def test_fractional_radius_xy_inclusive_configured_endpoint():
    c=config(7.5)
    assert observe_goal(c,[92.49,0.,0.],1) is None
    event=observe_goal(c,[92.5,0.,500.],2)
    assert event['frame']==2 and event['goal_tolerance_m']==7.5
    assert event['endpoint_xy']==[100.,0.]
    assert goal_config()['route_goal_tolerance_m']==10.
    with pytest.raises(ValueError):observe_goal(dict(c,ego_end={}),[0,0],1)


@pytest.mark.parametrize('mode',['agent_ego','scene_ego'])
def test_scoring_respects_saved_radius_not_native_terminal_or_expert_cleanup(mode):
    frames=[frame(1,0.),frame(2,92.)]
    for reason in ['ego_reached_goal','ego_destroyed','script_exit']:
        small=evaluate_leaderboard(frames,config(7.5,mode,reason))
        large=evaluate_leaderboard(frames,config(8.,mode,reason))
        assert small['metrics']['scenario_pass']['score']==0
        assert small['metrics']['route_completion']['score']<1
        assert large['metrics']['scenario_pass']['score']==1
        assert large['metrics']['route_completion']['score']==1
        assert large['metrics']['route_completion']['details']['goal_tolerance_m']==8.


def test_same_frame_failure_and_collision_survive_web_outcome_review():
    for reason,collisions in [('ego_out_of_bounds',[]),('ego_reached_goal',[
            dict(frame=2,other_actor_id=2,other_actor_type='vehicle.car')])]:
        c=config(10.,reason=reason)
        result=evaluate_leaderboard([frame(1,0.),frame(2,90.,collisions)],c)['metrics']
        outcome=result['scenario_pass']['details']
        assert outcome['valid'] and not outcome['passed']
        assert not review_saved_outcome(outcome,result['route_completion'],c['runtime_summary'])['passed']


@pytest.mark.parametrize('terminal',['step','ego_out_of_bounds','ego_reached_goal'])
def test_actual_algorithm_loop_uses_configured_goal_and_checks_same_frame_failure(terminal):
    tree=ast.parse((ROOT/'rtb_native/worker.py').read_text())
    episode=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='episode')
    loop=next(n for n in ast.walk(episode) if isinstance(n,ast.While) and ast.unparse(n.test)=='ticks < limits.max_ticks')
    calls=[];snap=S(frame=1,timestamp=S(elapsed_seconds=.05))
    ego=S(is_alive=True,get_location=lambda:S(x=90.,y=0.,z=100.),get_velocity=lambda:S(x=1.,y=0.))
    event=dict(kind='step') if terminal=='step' else dict(kind='finished',evidence=dict(reason=terminal))
    ns=dict(ticks=0,limits=S(max_ticks=2),advance=lambda:snap,ego=ego,
        monitor=S(update=lambda *a:False),agent=lambda:'control',client=None,world=None,
        apply_control=lambda *a:calls.append('control'),logger=S(log_tick=lambda *a,**kw:calls.append('log')),
        route_progress=lambda *a:(0.,200.),world_plan=[],max_progress=0.,config=config(),
        observe_goal=observe_goal,background=S(step=lambda f:calls.append('background') or event),
        save=lambda *a:None,out=Path('/unused'),math=__import__('math'),reason=None,status='failed',goal_evidence=None)
    exec(compile(ast.Module(body=[loop],type_ignores=[]),'native-loop','exec'),ns)
    assert calls==['control','log','background'] and ns['ticks']==1
    assert ns['reason']==('ego_out_of_bounds' if terminal=='ego_out_of_bounds' else 'ego_reached_goal')
    assert ns['status']==('failed' if terminal=='ego_out_of_bounds' else 'completed')


def test_expert_observer_uses_fractional_override_and_logs_arrival_frame(tmp_path,monkeypatch):
    monkeypatch.setenv('RTB_GOAL_TOLERANCE_M','7.5');monkeypatch.setenv('RTB_FOLLOW_EGO','0')
    monkeypatch.delenv('HQJ_DIAGNOSTIC_TICKS',raising=False)
    samples=iter([92.49,92.5]);position=[0.];ticks=[];logged=[]
    ego=S(id=1,is_alive=True,get_control=lambda:'authored',get_location=lambda:S(x=position[0],y=0.))
    def tick(*a,**kw):position[0]=next(samples);ticks.append(1);return len(ticks)
    world=S(tick=tick,get_snapshot=lambda:S(frame=len(ticks),find=lambda actor_id:ego,
        timestamp=S(elapsed_seconds=len(ticks)*.05)))
    view=ExpertWorld(world,config(),tmp_path,None);view.ego=ego;view.saw_ego=True
    view.logger=S(log_tick=lambda *a,**kw:logged.append(a));view.ready()
    view.tick()
    with pytest.raises(ExpertFinished):view.tick()
    assert len(logged)==2 and view.goal_evidence['frame']==2
    assert view.goal_evidence['goal_tolerance_m']==7.5 and view.reason=='ego_reached_goal'


def test_single_cli_and_batch_forward_radius(monkeypatch):
    from rtb_native import cli
    from rtb_batch import child_command
    seen=[];monkeypatch.setattr(cli,'run_one',lambda args,scene:seen.append(args.goal_tolerance_m) or 0)
    assert cli.main(['run','--model','expert_replay','--scenes','RTB085','--dry-run'])==0
    assert cli.main(['run','--model','expert_replay','--scenes','RTB085','--goal-tolerance-m','6.25','--dry-run'])==0
    assert seen==[10.,6.25]
    opts=dict(cpu_threads=1,wall_timeout=10,diagnostic_ticks=0,min_free_memory_mib=0,
        max_used_memory_mib=0,min_disk_free_gib=0,record_video=False,goal_tolerance_m=6.25)
    command=child_command(ROOT,dict(gpu_uuid='fake',port=11800),dict(model='expert_replay',scene='RTB085'),opts,Path('/unused'))
    assert command[command.index('--goal-tolerance-m')+1]=='6.25'
