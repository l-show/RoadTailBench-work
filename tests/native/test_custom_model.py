"""Custom model registration and execution contract without a simulator."""
import json
from pathlib import Path
from types import SimpleNamespace

from rtb_native import configuration, models


def test_custom_agent_uses_declared_entry_and_config_without_six_model_bridge(tmp_path, monkeypatch):
    entry=tmp_path/'agent.py'
    entry.write_text('''
from __future__ import annotations
from dataclasses import dataclass
@dataclass
class Options:
    config: str
def get_entry_point(): return "Agent"
class Agent:
    def __init__(self, host, port): self.address=(host,port)
    def set_global_plan(self, gps, world): self.plans=(gps,world)
    def setup(self, config): self.config=Options(config).config
    def sensors(self): return []
    def run_step(self, data, timestamp): return (data,timestamp)
''')
    monkeypatch.setattr(models,'install_model_api',lambda: (_ for _ in ()).throw(AssertionError('legacy bridge used')))
    monkeypatch.delenv('HQJ_AGENT_SPEC',raising=False)
    spec=dict(name='custom_test',constructor='rtb',entry_file=str(entry),agent_config='policy.json')
    agent=models.create_model(spec,['world'],['gps'],'localhost',2000)
    assert agent.address==('localhost',2000)
    assert agent.plans==(['gps'],['world'])
    assert agent.config=='policy.json'
    assert agent.run_step({'front':(42,'image')},2.1)==({'front':(42,'image')},2.1)


def test_custom_environment_needs_no_model_zoo_runtime(tmp_path, monkeypatch):
    prefix=tmp_path/'envs/custom'
    site=prefix/'lib/python3.10/site-packages';site.mkdir(parents=True)
    carla=tmp_path/'carla/PythonAPI/carla';carla.mkdir(parents=True)
    code=tmp_path/'policy';code.mkdir()
    monkeypatch.setattr(configuration,'ROOT',tmp_path)
    monkeypatch.setattr(configuration,'BENCH',tmp_path)
    monkeypatch.setattr(configuration,'ZOO',tmp_path/'missing_zoo')
    monkeypatch.setattr(configuration,'system_config',lambda:dict(conda_root=str(tmp_path),carla_root=str(tmp_path/'carla')))
    monkeypatch.setattr(configuration.subprocess,'check_output',lambda *a,**k:'3.10\n')
    python,env=configuration.environment('custom',dict(conda_env='custom',constructor='rtb',python_paths=[str(code)]),'2')
    paths=json.loads(env['RTB_PYTHON_PATHS'])
    assert str(code) in paths and str(site) in paths
    assert all('missing_zoo' not in p for p in paths)
    assert env['CUDA_VISIBLE_DEVICES']=='2'


def test_custom_preflight_rejects_missing_declared_assets(tmp_path, monkeypatch):
    import pytest
    from rtb_native import preflight
    spec=tmp_path/'spec.json'
    spec.write_text(json.dumps(dict(name='custom',constructor='rtb',required_assets=[str(tmp_path/'missing.pt')])) )
    monkeypatch.setenv('HQJ_AGENT_SPEC',str(spec))
    monkeypatch.setattr(preflight,'load_module',lambda *a:SimpleNamespace(get_entry_point=lambda:'Agent',Agent=object))
    with pytest.raises(FileNotFoundError):preflight.main()
