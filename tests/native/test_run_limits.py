"""Observed failure guards: no simulator, model imports or GPU needed."""
import math
from types import SimpleNamespace as S
import pytest
from rtb_native.run_limits import (RunLimitMonitor, ObservedLimitFailure, limit_policy, validate_limit)


def test_speed_is_strict_3d_and_disabled_limits_do_not_reject():
    guard=RunLimitMonitor([[0,0],[100,0]],limit_policy(150,0))
    guard.check((0,0,0),(0,0,150/3.6),1,.05)
    with pytest.raises(ObservedLimitFailure) as exc:
        guard.check((0,0,-100),(0,0,-42),2,.10)
    assert exc.value.evidence['reason']=='ego_speed_limit_exceeded'
    assert exc.value.evidence['frame']==2
    RunLimitMonitor([],limit_policy(0,0)).check((999,999,-999),(100,100,100),3,.15)


def test_distance_is_to_segments_not_vertices_or_current_reference_timestamp():
    guard=RunLimitMonitor([[0,0,90],[0,0,90],[100,0,90]],limit_policy(0,20))
    guard.check((50,20,-999),(0,0,0),1,.05)
    assert guard.reference_distance(50,1)==pytest.approx(1)
    assert guard.reference_distance(103,4)==pytest.approx(5)
    with pytest.raises(ObservedLimitFailure) as exc:guard.check((50,20.001,0),(0,0,0),2,.1)
    assert exc.value.evidence['reason']=='ego_reference_distance_exceeded'
    assert exc.value.evidence['reference_distance_m']==pytest.approx(20.001)


def test_policy_validation_missing_reference_and_expert_exemption():
    for bad in [-1,float('nan'),float('inf')]:
        with pytest.raises(ValueError):validate_limit(bad)
    with pytest.raises(ValueError):RunLimitMonitor([],limit_policy())
    p=limit_policy(150,20,expert=True)
    assert p['max_speed_kmh']==p['max_reference_distance_m']==0
    RunLimitMonitor([],p).check((1e6,1e6,-1e6),(1000,0,0),1,.05)


def test_limit_failure_is_valid_failed_outcome_even_if_geometric_completion_is_one():
    from leaderboard.metrics.scenario_pass_rate import run_outcome
    frames=[dict(ego=dict(location=[0,0,0]),collisions=[])]
    config=dict(ego_mode='agent_ego',runtime_summary=dict(status='failed',termination_reason='ego_reference_distance_exceeded'),
                algorithm_run_limits=limit_policy())
    context={'route_completion':{'score':1.,'details':{'min_goal_distance_m':0.,'goal_tolerance_m':10.}}}
    outcome=run_outcome(frames,config,context)
    assert outcome['valid'] and not outcome['passed']
    assert outcome['algorithm_limit_failure']=='ego_reference_distance_exceeded'
    # Historical configs do not acquire a new outcome rule retroactively.
    config.pop('algorithm_run_limits')
    assert run_outcome(frames,config,context)['passed']


def test_worker_observes_limits_before_model_inference_and_retains_terminal_frame():
    import ast
    from pathlib import Path
    tree=ast.parse((Path(__file__).resolve().parents[2]/'rtb_native/worker.py').read_text())
    episode=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='episode')
    advance=next(n for n in ast.walk(episode) if isinstance(n,ast.FunctionDef) and n.name=='advance')
    calls=[]
    ego=S(is_alive=True,get_location=lambda:S(x=50,y=21,z=0),get_velocity=lambda:S(x=0,y=0,z=0))
    world=S(get_snapshot=lambda:S(frame=1,timestamp=S(elapsed_seconds=.05)),tick=lambda timeout:2)
    context=S(update=lambda snapshot:calls.append('snapshot'))
    ns=dict(world=world,RuntimeContext=context,guard_armed=True,ego=ego,
            guard=RunLimitMonitor([[0,0],[100,0]],limit_policy()),follow_ego=False)
    # Advancing one physics frame must fail before another control/prediction can run.
    exec(compile(ast.Module(body=[advance],type_ignores=[]),'worker-advance','exec'),ns)
    with pytest.raises(ObservedLimitFailure):ns['advance']()
    assert calls==['snapshot']
    handler=next(n for n in ast.walk(episode) if isinstance(n,ast.ExceptHandler) and
                 isinstance(n.type,ast.Name) and n.type.id=='ObservedLimitFailure')
    assert any(isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='log_tick' for n in ast.walk(handler))
