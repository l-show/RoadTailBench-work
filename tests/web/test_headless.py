"""Web/CLI rendering agreement and requested resource defaults."""
import pytest
from tests.web.test_console import manager


def test_web_defaults_and_explicit_rendering_match_native_command(manager):
    manager.create(dict(models=['expert_replay'],scenes=['RTB001'],gpu='0',mode='managed'))
    job=manager.state['jobs'][0]
    assert job['options']['max_used_memory_mib']==0
    assert job['options']['min_free_memory_mib']==10240
    command=manager.command(job)
    assert command[command.index('--render-mode')+1]=='auto'
    assert '--preflight-run' in command
    assert manager.state['paused'] is True
    assert '--ego-stabilization-ticks' in command and '--save-input-images' not in command
    for model,mode in [('transfuser_garage','managed'),('expert_replay','existing')]:
        with pytest.raises(ValueError):
            manager.create(dict(models=[model],scenes=['RTB001'],gpu='0',mode=mode,render_mode='no-rendering'))


def test_visible_owned_queue_uses_native_windowed_and_debug_result_root(manager):
    manager.create(dict(models=['expert_replay'],scenes=['RTB004','RTB006'],gpu='0',mode='managed_windowed'))
    for job in manager.state['jobs']:
        command=manager.command(job)
        assert '--windowed' in command and '--existing-carla' not in command
        assert command[command.index('--output-root')+1]==str(manager.outputs.resolve())


def test_map_preparation_error_retries_without_pause(manager):
    from rtb_native.telemetry import atomic_json
    manager.create(dict(models=['expert_replay'],scenes=['RTB004','RTB006'],repeats=1,gpu='0',mode='existing'))
    manager.action('resume');manager.step()
    job,process,_=next(iter(manager.active.values()))
    atomic_json(manager.directory/('result_'+job['id']+'.json'),dict(existing_server_action_required=True,error='CARLA map mismatch'))
    process.code=1;manager.step()
    assert not manager.state['paused'] and manager.active
    assert not manager.state.get('skipped_scenes') and job['consecutive_invalid']==1
    retry=next(row for row in manager.state['jobs'] if row.get('retry_of')==job['id'])
    assert retry['slot_id']==job['slot_id'] and retry['repeat']==job['repeat']


def test_incomplete_owned_cleanup_retries_same_slot_without_pausing(manager):
    from rtb_native.telemetry import atomic_json
    manager.create(dict(models=['expert_replay'],scenes=['RTB004','RTB006'],repeats=1,gpu='0',mode='managed'))
    manager.action('resume');manager.step()
    job,process,_=next(iter(manager.active.values()))
    atomic_json(manager.directory/('result_'+job['id']+'.json'),dict(cleanup_error='ports still occupied'))
    process.code=1;manager.step()
    assert not manager.state['paused'] and manager.active
    assert job['cleanup_error']=='ports still occupied'
    retry=next(iter(manager.active.values()))[0]
    assert retry['retry_of']==job['id'] and retry['slot_id']==job['slot_id']
    assert job['consecutive_invalid']==1 and job['error']=='Attempt cleanup failed: ports still occupied'
