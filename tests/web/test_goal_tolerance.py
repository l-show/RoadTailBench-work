"""Web payload persistence, retries, and report policy isolation."""
import json
from pathlib import Path
import pytest
from tests.web.test_console import manager
from tests.web.test_model_reports import scene_run
from rtb_web.results import build_report


def test_queue_default_custom_radius_saved_and_forwarded(manager):
    base=dict(models=['transfuser_garage'],scenes=['RTB085'],gpu='0',repeats=1)
    manager.create(base)
    manager.create(dict(base,goal_tolerance_m=6.25))
    for job,value in zip(manager.state['jobs'],[10.,6.25]):
        assert job['options']['goal_tolerance_m']==value
        cmd=manager.command(job)
        assert float(cmd[cmd.index('--goal-tolerance-m')+1])==value
    saved=json.loads((manager.directory/'queue.json').read_text())
    assert saved['jobs'][-1]['options']['goal_tolerance_m']==6.25
    for bad in [0,-1,'',None,True,float('nan'),float('inf')]:
        with pytest.raises(ValueError):manager.create(dict(base,goal_tolerance_m=bad))
    assert len(manager.state['jobs'])==2


def test_reports_reject_different_goal_tolerances_across_scenes(tmp_path,monkeypatch):
    import rtb_web.results as results
    monkeypatch.setattr(results,'render_report',lambda *a:None)
    folders=[]
    for scene,radius in [('RTB004',10.),('RTB006',7.5)]:
        folder=tmp_path/'transfuser_garage'/(scene+'_native_test');scene_run(folder,scene)
        path=folder/'leaderboard_scenario_config.json';data=json.loads(path.read_text())
        data.update(completion_policy='native_configured_goal.v1',route_goal_tolerance_m=radius)
        path.write_text(json.dumps(data));folders.append(folder)
    with pytest.raises(ValueError,match='政策不同'):
        build_report(folders,tmp_path/'report','transfuser_garage',None)


def test_form_exposes_and_sends_custom_goal_radius():
    root=Path(__file__).resolve().parents[2]
    assert 'id="goal-tolerance-m"' in (root/'rtb_web/static/index.html').read_text()
    assert "goal_tolerance_m:Number($('goal-tolerance-m').value)" in (root/'rtb_web/static/app.js').read_text()
