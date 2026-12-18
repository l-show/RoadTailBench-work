import io
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from rtb_native.background import TerminalEvidence


def test_101_explicit_joint_endpoint_is_terminal_evidence():
    capture=TerminalEvidence(io.StringIO())
    capture.write('[场景结束] 主车和背景车均已到达各自终点附近。\n')
    assert capture.evidence['reason']=='ego_reached_goal'
    assert capture.evidence['source']=='authored_scene_terminal'


def test_101_generic_cleanup_or_npc_endpoint_is_not_completion():
    for text in ('[清理完成] 所有资源已回收。', '背景车已到达终点附近。',
                 '[场景结束] 主车和背景车未到达各自终点附近。'):
        capture=TerminalEvidence(io.StringIO())
        capture.write(text+'\n')
        assert capture.evidence is None


@pytest.mark.parametrize('elapsed,ego_distance,npc_distance,completed',[
    (8.01,7.99,7.99,True),
    (8.,7.,7.,False),
    (9.,8.,7.,False),
    (9.,7.,8.,False),
])
def test_101_authored_terminal_requires_both_vehicles_within_original_radius(
        elapsed,ego_distance,npc_distance,completed):
    source=Path(__file__).resolve().parents[2]/'RoadTailBench/scene_ego/RTB101_scene_ego.py'
    tree=ast.parse(source.read_text())
    main=next(node for node in tree.body if isinstance(node,ast.FunctionDef) and node.name=='main')
    loop=next(node for node in ast.walk(main) if isinstance(node,ast.While) and
        any(isinstance(child,ast.Assign) and any(isinstance(target,ast.Name) and
            target.id=='ego_arrived' for target in child.targets) for child in node.body))
    start=next(index for index,node in enumerate(loop.body) if isinstance(node,ast.Assign) and
        any(isinstance(target,ast.Name) and target.id=='ego_arrived' for target in node.targets))
    wrapper=ast.For(target=ast.Name(id='once',ctx=ast.Store()),
        iter=ast.Tuple(elts=[ast.Constant(value=1)],ctx=ast.Load()),
        body=loop.body[start:start+3],orelse=[])
    capture=TerminalEvidence(io.StringIO())
    namespace=dict(sim_time=elapsed,EGO_END_LOC=object(),BG_END_LOC=object(),
        ego_loc=SimpleNamespace(distance=lambda goal:ego_distance),
        bg_loc=SimpleNamespace(distance=lambda goal:npc_distance),
        print=lambda text:capture.write(text+'\n'))
    exec(compile(ast.fix_missing_locations(ast.Module(body=[wrapper],type_ignores=[])),str(source),'exec'),namespace)
    assert bool(capture.evidence)==completed
    if completed:assert capture.evidence['reason']=='ego_reached_goal'


def test_101_joint_endpoint_message_can_arrive_in_fragments():
    capture=TerminalEvidence(io.StringIO())
    capture.write('[场景结束] 主车和背景车')
    assert capture.evidence is None
    capture.write('均已到达各自终点附近。')
    assert capture.evidence is None
    capture.write('\n')
    assert capture.evidence['reason']=='ego_reached_goal'
