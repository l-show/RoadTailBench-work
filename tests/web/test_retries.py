"""Slot accounting, restart migration and isolated queues; no GPU inference."""
import json
import sys
from pathlib import Path
from rtb_native.telemetry import atomic_json
from rtb_web.queue import QueueManager
from rtb_web.server import Console, handler, ThreadingHTTPServer
sys.path.insert(0,str(Path(__file__).parent))
from test_console import manager, make_run, DEVICES, Process


def create(manager):
    manager.create(dict(models=['transfuser_garage'],scenes=['RTB085','RTB099'],repeats=5,
                        mode='managed',gpu='0'))
    manager.action('resume');manager.step()


def finish(manager, valid=False):
    job,process,_=next(iter(manager.active.values()))
    folder=manager.outputs/job['model']/('RTB085_native_'+job['id'])
    if valid:make_run(folder,False,status='failed')
    else:
        folder.mkdir(parents=True)
        atomic_json(folder/'leaderboard_run_summary.json',dict(status='failed',termination_reason='startup_failed',error='UE SIGSEGV'))
    atomic_json(manager.directory/('result_'+job['id']+'.json'),dict(output=str(folder)))
    process.code=0 if valid else 1
    manager.step()
    return job


def test_five_invalid_attempts_skip_scene_without_losing_following_scene(manager):
    create(manager)
    original=[j['id'] for j in manager.state['jobs']]
    for i in range(5):
        j=finish(manager)
        assert j['consecutive_invalid']==i+1 and not manager.state['paused']
    active=next(iter(manager.active.values()))[0]
    assert active['scene']=='RTB099'
    assert len(manager.state['skipped_scenes'])==1
    assert len(manager.state['skipped_scenes'][0]['unfilled_slots'])==5
    assert all(next(j for j in manager.state['jobs'] if j['id']==key) for key in original)
    p=manager.snapshot()['repetition_progress']
    assert p==dict(target=10,valid=0,pending=5,unfilled=5,attempts=14)


def test_valid_algorithm_failure_consumes_one_slot_and_resets_streak(manager):
    create(manager)
    first=finish(manager)
    valid=finish(manager,True)
    assert valid['slot_id']==first['slot_id'] and valid['scoring_valid']
    assert manager.state['invalid_streaks'][manager.group_key(valid)]==0
    assert next(iter(manager.active.values()))[0]['repeat']==2
    assert manager.snapshot()['repetition_progress']['valid']==1
    failed=finish(manager)
    assert failed['consecutive_invalid']==1


def test_migration_requeues_invalid_once_preserves_normal_failure(tmp_path):
    state=tmp_path/'state';state.mkdir()
    folder=tmp_path/'outputs/transfuser_garage/RTB085_native_existing';make_run(folder,False,status='failed')
    base=dict(batch='b',model='transfuser_garage',scene='RTB085',repeat=1,gpu='GPU-test-0',gpu_index=0,
        port=11800,mode='managed',options={},follow_ego=True,status='failed')
    jobs=[dict(base,id='valid',output=str(folder)),dict(base,id='invalid',output=str(tmp_path/'bad'))]
    Path(jobs[1]['output']).mkdir()
    atomic_json(state/'queue.json',dict(jobs=jobs,paused=True))
    q=QueueManager(state,outputs=tmp_path/'outputs',gpu_discovery=lambda:DEVICES)
    assert len(q.state['jobs'])==3
    assert q.state['jobs'][0]['scoring_valid']
    assert q.state['jobs'][2]['retry_of']=='invalid'
    saved=json.loads((state/'queue.json').read_text());q.close()
    q=QueueManager(state,outputs=tmp_path/'outputs',gpu_discovery=lambda:DEVICES)
    assert len(q.state['jobs'])==3 and q.state['paused'];q.close()


def test_debug_queue_resource_collision_and_output_root(manager,tmp_path):
    debug=QueueManager(tmp_path/'debugstate',outputs=tmp_path/'debug_outputs',
        popen=lambda *a,**k:Process(999),gpu_discovery=lambda:DEVICES)
    manager.peers=[debug];debug.peers=[manager]
    create(manager);create(debug)
    assert not debug.active
    job=debug.state['jobs'][0];cmd=debug.command(job)
    assert cmd[cmd.index('--output-root')+1]==str(debug.outputs.resolve())
    assert debug.state['paused'] is False
    for process in manager.test_processes:process.code=130
    manager.action('pause');manager.step();debug.step()
    assert len(debug.active)==1
    debug.action('pause')
    for job,process,log in debug.active.values():process.code=130
    debug.close()


def test_debug_http_scope_has_separate_jobs_results_and_pause(manager,tmp_path):
    import threading
    from urllib.request import Request,urlopen
    debug=QueueManager(tmp_path/'debugstate',outputs=tmp_path/'debug_outputs',
        popen=lambda *a,**k:Process(999),gpu_discovery=lambda:DEVICES)
    main_console,debug_console=Console(manager),Console(debug)
    debug_console.token=main_console.token
    server=ThreadingHTTPServer(('127.0.0.1',0),handler(main_console,debug_console))
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    base='http://127.0.0.1:'+str(server.server_port)
    try:
        data=dict(models=['transfuser_garage'],scenes=['RTB085'],gpu='0',mode='managed',repeats=5)
        request=Request(base+'/api/jobs?scope=debug',data=json.dumps(data).encode(),
            headers={'X-RTB-Token':main_console.token},method='POST')
        assert json.load(urlopen(request))['count']==5
        assert len(json.load(urlopen(base+'/api/state?scope=debug'))['jobs'])==5
        assert not json.load(urlopen(base+'/api/state'))['jobs']
        assert debug.state['paused'] and manager.state['paused']
        folder=debug.outputs/'transfuser_garage/RTB085_native_debug';make_run(folder)
        assert json.load(urlopen(base+'/api/state?scope=debug'))['runs'][0]['path']==str(folder)
        assert not json.load(urlopen(base+'/api/state'))['runs']
    finally:
        server.shutdown();server.server_close();debug.close()


def test_default_repeat_target_is_five(manager):
    result=manager.create(dict(models=['transfuser_garage'],scenes=['RTB085'],gpu='0',mode='managed'))
    assert result['count']==5
    assert {j['repeat'] for j in manager.state['jobs']}=={1,2,3,4,5}


def test_five_managed_cleanup_failures_skip_only_scene_and_do_not_pause_other_gpu(manager):
    manager.create(dict(models=['transfuser_garage'],scenes=['RTB085','RTB099'],repeats=5,mode='managed',gpu='0'))
    manager.create(dict(models=['sparsedrive_v2'],scenes=['RTB001'],repeats=1,mode='managed',gpu='1',base_port=11900))
    manager.action('resume');manager.step()
    peer=next(row for row in manager.active.values() if row[0]['model']=='sparsedrive_v2')
    for attempt in range(5):
        job,process,_=next(row for row in manager.active.values() if row[0]['model']=='transfuser_garage')
        atomic_json(manager.directory/('result_'+job['id']+'.json'),dict(cleanup_error='Port unavailable after shutdown'))
        process.code=1;manager.step()
        assert not manager.state['paused'] and job['consecutive_invalid']==attempt+1
        assert peer[0]['id'] in manager.active
    assert len(manager.state['skipped_scenes'])==1
    assert manager.state['skipped_scenes'][0]['scene']=='RTB085'
    assert next(row[0] for row in manager.active.values() if row[0]['model']=='transfuser_garage')['scene']=='RTB099'


def test_scheduler_error_is_logged_without_pausing(manager):
    manager.action('resume')
    manager.record_scheduler_error(RuntimeError('temporary dispatcher error'))
    assert not manager.state['paused'] and manager.state['scheduler_error_count']==1
    events=(manager.directory/'scheduler_errors.jsonl').read_text().splitlines()
    assert json.loads(events[0])['error']=='temporary dispatcher error'


def test_existing_server_errors_also_skip_after_five_and_continue(manager):
    manager.create(dict(models=['transfuser_garage'],scenes=['RTB085','RTB099'],repeats=1,mode='existing',gpu='0'))
    manager.action('resume');manager.step()
    for index in range(5):
        job,process,_=next(iter(manager.active.values()))
        atomic_json(manager.directory/('result_'+job['id']+'.json'),dict(existing_server_action_required=True,error='server offline'))
        process.code=1;manager.step()
        assert not manager.state['paused']
    assert next(iter(manager.active.values()))[0]['scene']=='RTB099'
    assert manager.state['skipped_scenes'][0]['scene']=='RTB085'
