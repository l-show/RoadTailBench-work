"""Authored ego identity, external-control ownership and stacked-road regression checks."""
import ast
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace as S

import pytest

ROOT = Path(__file__).resolve().parents[2]
BENCH = ROOT / 'RoadTailBench'
sys.path.insert(0, str(ROOT))


def load_function(scene, name, **values):
    source = BENCH / 'scenarios' / (scene + '.py')
    tree = ast.parse(source.read_text(encoding='utf-8-sig'))
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == name)
    namespace = dict(values)
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(source), 'exec'), namespace)
    return namespace[name]


@pytest.mark.parametrize('scene', ['RTB006', 'RTB067'])
def test_endpoint_guard_matches_the_authored_audi_not_background(scene):
    tree = ast.parse((BENCH / 'scenarios' / (scene + '.py')).read_text())
    type_id = next(ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
                   and any(isinstance(t, ast.Name) and t.id == '_RTB_OPT_EGO_TYPE_ID' for t in n.targets))
    match = load_function(scene, '_rtb_opt_actor_matches_ego',
                          _rtb_opt_is_alive=lambda actor: actor.is_alive,
                          _RTB_OPT_EGO_TYPE_ID=type_id, _RTB_OPT_EGO_ROLE_NAMES=['ego', 'hero'])
    assert match(S(is_alive=True, attributes={}, type_id='vehicle.audi.tt'))
    assert not match(S(is_alive=True, attributes={}, type_id='vehicle.toyota.prius'))
    assert not match(S(is_alive=True, attributes={}, type_id='vehicle.mitsubishi.fusorosa'))


def test_numeric_fleet_ego_is_tagged_in_expert_and_removed_from_agent():
    for folder, suffix in [('scenarios', ''), ('scene_ego', '_scene_ego'), ('agent_ego', '_agent_ego')]:
        tree = ast.parse((BENCH / folder / ('RTB070' + suffix + '.py')).read_text())
        assignment = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                          and any(isinstance(t, ast.Name) and t.id == 'vehicle_configs' for t in n.targets))
        entries = assignment.value.elts
        ids = [ast.literal_eval(next(v for k, v in zip(n.keys, n.values) if ast.literal_eval(k) == 'id')) for n in entries]
        assert (2 in ids) == (folder != 'agent_ego')
        if folder != 'agent_ego':
            ego = entries[ids.index(2)]
            assert ast.literal_eval(next(v for k, v in zip(ego.keys, ego.values) if ast.literal_eval(k) == 'role_name')) == 'ego'


def test_agent_variants_do_not_spawn_or_take_over_the_external_ego():
    source = (BENCH / 'agent_ego/RTB115_agent_ego.py').read_text()
    tree = ast.parse(source)
    v2 = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
              and any(isinstance(t, ast.Name) and t.id == 'v2' for t in n.targets))
    assert isinstance(v2.value.func, ast.Name) and v2.value.func.id == '_rtb_agent_find_ego'
    configs = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                   and any(isinstance(t, ast.Name) and t.id == 'pid_configs' for t in n.targets))
    assert not any(isinstance(n, ast.Name) and n.id == 'v2' for n in ast.walk(configs.value))
    source = (BENCH / 'agent_ego/RTB077_agent_ego.py').read_text()
    assert 'ego.set_autopilot(' not in source
    assert 'tm.set_route(ego' not in source
    assert 'for vehicle in [ego' not in source
    for scene,var in [('RTB084','prius'),('RTB085','audi')]:
        source=(BENCH/'agent_ego'/(scene+'_agent_ego.py')).read_text()
        assert var+'.set_autopilot(' not in source
    source=(BENCH/'agent_ego/RTB067_agent_ego.py').read_text()
    assert "agent_ego = setup_agent(" not in source


def test_updated_agent_entries_define_the_ego_helpers_they_call():
    for scene in ['RTB001','RTB006','RTB009','RTB032','RTB051','RTB057','RTB067',
                  'RTB070','RTB077','RTB078','RTB084','RTB085','RTB101','RTB102',
                  'RTB109','RTB115','RTB116','RTB120','RTB123']:
        tree=ast.parse((BENCH/'agent_ego'/(scene+'_agent_ego.py')).read_text())
        definitions={n.name for n in tree.body if isinstance(n,ast.FunctionDef)}
        names={n.id for n in ast.walk(tree) if isinstance(n,ast.Name)}
        if '_rtb_agent_find_ego' in names:
            assert '_rtb_agent_find_ego' in definitions,scene
            for variable in ('_RTB_AGENT_EGO_TYPE_ID','_RTB_AGENT_EGO_START_XY'):
                assert any(isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id==variable for t in n.targets) for n in tree.body),scene


def test_stacked_road_absolute_spawn_does_not_double_add_clearance(monkeypatch):
    from rtb_native.navigation import ego_spawn_transform
    def location(*args, **kw):
        return S(**(dict(zip(('x','y','z'),args)) if args else kw))
    fake = S(Location=location, Rotation=lambda **kw: S(**kw),
             Transform=lambda loc, rot: S(location=loc, rotation=rot))
    monkeypatch.setitem(sys.modules, 'carla', fake)
    metadata = json.loads((BENCH / 'metadata/RTB123.json').read_text())
    spawn = ego_spawn_transform(metadata, S(location=S(x=56.8,y=64.3,z=50),rotation=S(yaw=-50.25)))
    assert spawn.location.z == 52
    assert spawn.location.x == 56.882
    assert spawn.rotation.yaw == -50.55
    fallback = ego_spawn_transform({}, S(location=S(x=1,y=2,z=3), rotation=S(yaw=4)))
    assert fallback.location.z == 3.5


@pytest.mark.skipif(not (BENCH/"scenarios/场景元文件Ultra.xlsx").exists(), reason="Requires the source metadata workbook")
def test_metadata_generator_uses_x_y_yaw_columns_and_preserves_explicit_spawn():
    spec = importlib.util.spec_from_file_location('ultra_generator', BENCH / 'scripts/generate_metadata.py')
    generator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(generator)
    rows, _ = generator.load_rows_and_taxonomy()
    generated = generator.build_metadata(rows['RTB102'])
    assert generated['reference_trajectory_points'] == 13
    assert generated['reference_trajectory'][3] == [3.827, 70.758, -90.816]
    assert generator.build_metadata(rows['RTB123'])['ego_spawn']['location']['z'] == 52
    for scene in ['RTB001', 'RTB051', 'RTB077', 'RTB078', 'RTB101', 'RTB102', 'RTB109', 'RTB120']:
        actual = json.loads((BENCH / 'metadata' / (scene + '.json')).read_text())
        generated = generator.build_metadata(rows[scene])
        for field in ('ego_model', 'ego_start', 'ego_end', 'reference_trajectory', 'reference_trajectory_points', 'trajectory_length_m'):
            assert actual[field] == generated[field], (scene, field)
