"""Common navigation recovers reverse travel without changing map geometry."""
import math
import ast
from enum import IntEnum
from pathlib import Path
import sys
from types import SimpleNamespace as S
import pytest
from rtb_native.geometric_navigation import GeometryGraph
from rtb_native.navigation import NavigationCommand

XML='''<OpenDRIVE><road id="0" length="20"><lanes><laneSection s="0"><left>
<lane id="1" type="driving"><roadMark laneChange="none"/></lane>
<lane id="2" type="driving"><roadMark laneChange="none"/></lane>
</left></laneSection></lanes></road></OpenDRIVE>'''


def test_reverse_and_solid_line_crossing_use_same_geometric_graph(monkeypatch):
    def location(x=0,y=0,z=0):return S(x=x,y=y,z=z)
    monkeypatch.setitem(sys.modules,'carla',S(Location=location,Rotation=lambda **kw:S(**kw),
        Transform=lambda loc,rot:S(location=loc,rotation=rot)))
    def waypoint(road,lane,s):
        return S(road_id=road,section_id=0,lane_id=lane,s=s,lane_width=3.5,
                 transform=S(location=location(s,lane*3.5,0)),next=lambda d:[],previous=lambda d:[])
    m=S(to_opendrive=lambda:XML,get_waypoint_xodr=waypoint)
    g=GeometryGraph(m)
    route=g.route([location(18,3.5,0),location(2,7,0)])
    assert route[0][0].location.x==pytest.approx(18,abs=.01)
    assert route[-1][0].location.x==pytest.approx(2,abs=.01)
    assert route[-1][0].location.y==7
    assert any(abs(abs(t.rotation.yaw)-180)<1e-6 for t,c in route)
    for (a,_),(b,_) in zip(route,route[1:]):
        assert math.hypot(a.location.x-b.location.x,a.location.y-b.location.y)<=1.01
    assert not g.connectors
    assert all(isinstance(command, int) for _, command in route)


def test_geometric_graph_never_crosses_between_road_levels():
    import networkx as nx
    def wp(road,lane,s):
        return S(road_id=road,section_id=0,lane_id=lane,s=s,lane_width=3.5,
            transform=S(location=S(x=s,y=lane*3.5,z=(lane-1)*5)),next=lambda d:[],previous=lambda d:[])
    g=GeometryGraph(S(to_opendrive=lambda:XML,get_waypoint_xodr=wp))
    assert nx.number_connected_components(g.graph)==2


def test_navigation_commands_keep_carla_values_and_sparse_onehot_contract():
    import numpy as np
    root = Path(__file__).resolve().parents[2]
    # Actual model preprocessing, isolated from GPU/model imports.
    adapter = root/"RoadTailBench-zoo/runtime/sparsedrive_b2d_agent_hqj6sfbb.py"
    if not adapter.is_file():pytest.skip("Requires external SparseDrive adapter")
    tree = ast.parse(adapter.read_text())
    step = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'run_step')
    begin = next(i for i, n in enumerate(step.body) if isinstance(n, ast.Assign)
                 and any(isinstance(t, ast.Name) and t.id == 'command' for t in n.targets))
    end = next(i for i, n in enumerate(step.body) if isinstance(n, ast.Assign)
               and any(isinstance(t, ast.Subscript) and isinstance(t.value, ast.Name)
                       and t.value.id == 'results' and isinstance(t.slice, ast.Constant)
                       and t.slice.value == 'gt_ego_fut_cmd' for t in n.targets))
    code = compile(ast.Module(body=step.body[begin:end+1], type_ignores=[]), '<sparse command contract>', 'exec')
    expected = dict(VOID=-1, LEFT=1, RIGHT=2, STRAIGHT=3, LANEFOLLOW=4, CHANGELANELEFT=5, CHANGELANERIGHT=6)
    for name, value in expected.items():
        command = NavigationCommand[name]
        assert isinstance(command, IntEnum) and isinstance(command, int)
        assert command.value == value and command.name == name and int(command) == value
        env = dict(tick_data={'command_near': command}, results={}, np=np)
        exec(code, env)
        expected_index = (4 if value < 0 else value) - 1
        assert np.flatnonzero(env['results']['gt_ego_fut_cmd']).tolist() == [expected_index]
