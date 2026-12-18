"""Web form/CLI and repetition accounting for optional algorithm failure limits."""
import sys
from pathlib import Path
import pytest
sys.path.insert(0,str(Path(__file__).parent))
from test_console import manager


def test_web_limit_options_default_override_and_disable(manager):
    manager.create(dict(models=['transfuser_garage'],scenes=['RTB085'],gpu='0',repeats=1))
    job=manager.state['jobs'][0]
    assert job['options']['max_speed_kmh']==150
    assert job['options']['max_reference_distance_m']==20
    cmd=manager.command(job)
    assert cmd[cmd.index('--max-speed-kmh')+1]=='150.0'
    manager.create(dict(models=['transfuser_garage'],scenes=['RTB085'],gpu='0',repeats=1,max_speed_kmh=0,max_reference_distance_m=35.5))
    assert manager.state['jobs'][-1]['options']['max_reference_distance_m']==35.5
    for bad in [-1,float('nan'),float('inf')]:
        with pytest.raises(ValueError):manager.create(dict(models=['transfuser_garage'],scenes=['RTB085'],gpu='0',max_speed_kmh=bad))


def test_deleted_attempt_does_not_fill_slot_and_existing_replacement_does(manager):
    jobs=[dict(id='old',slot_id='old',status='failed',scoring_valid=True,result_deleted=True),
          dict(id='new',slot_id='old',status='pending')]
    assert manager.repetition_progress(jobs)==dict(target=1,valid=0,pending=1,unfilled=0,attempts=2)
    jobs[1].update(status='failed',scoring_valid=True)
    assert manager.repetition_progress(jobs)['valid']==1


def test_web_controls_are_wired_to_payload():
    root=Path(__file__).resolve().parents[2]
    html=(root/'rtb_web/static/index.html').read_text();js=(root/'rtb_web/static/app.js').read_text()
    for key in ['max-speed-kmh','max-reference-distance-m']:
        assert 'id="'+key+'"' in html and "$('"+key+"').value" in js
