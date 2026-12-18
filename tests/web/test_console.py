"""Queue/API/result tests use fake subprocesses and synthetic observations."""
import csv
import importlib.util
import json
from pathlib import Path
import signal
import sys
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/'RoadTailBench'))
from rtb_web.queue import QueueManager, scene_catalog
from rtb_web.results import build_report, find_runs
from rtb_web.server import Console, handler, ThreadingHTTPServer
from rtb_native.launcher import record_interruption
from rtb_native.telemetry import atomic_json, EgoTelemetry
from leaderboard.metrics.evaluator import evaluate_leaderboard


DEVICES=[dict(index=i,uuid='GPU-test-'+str(i),name='Test GPU',free_mib=20000,total_mib=24000,used_mib=4000) for i in range(2)]


class Process:
    def __init__(self,pid):self.pid=pid;self.code=None;self.signals=[]
    def poll(self):return self.code
    def send_signal(self,value):self.signals.append(value)


@pytest.fixture
def manager(tmp_path):
    processes=[]
    def popen(command,**kwargs):
        process=Process(1000+len(processes));process.command=command;processes.append(process);return process
    host=QueueManager(tmp_path/'state',outputs=tmp_path/'outputs',popen=popen,gpu_discovery=lambda:DEVICES)
    host.test_processes=processes
    yield host
    for process in processes:process.code=130
    host.close()


def payload(**kwargs):
    return dict(models=['transfuser_garage','sparsedrive_v2'],scenes=['RTB085','RTB099'],repeats=2,
                assignments={'transfuser_garage':'0','sparsedrive_v2':'1'},mode='managed',base_port=11800,**kwargs)


def test_scene_catalog_matches_all_metadata_tags():
    rows=scene_catalog()
    assert len(rows)==108
    row=next(r for r in rows if r['id']=='RTB085')
    assert row['region']=='山区场景' and 'Merging' in row['behaviors'] and '恶劣天气' in row['hazards']


def test_retired_ablation_is_absent_and_cannot_be_queued(manager):
    scenes = {row['id'] for row in scene_catalog()}
    assert 'RTB112' in scenes
    assert 'RTB112E' not in scenes
    assert {scene for scene in scenes if scene.endswith('E')} == {
        'RTB002E', 'RTB007E', 'RTB026E', 'RTB034E',
        'RTB071E', 'RTB082E', 'RTB085E', 'RTB099E',
    }
    request = payload()
    request['scenes'] = ['RTB112E']
    with pytest.raises(ValueError, match='场景'):
        manager.create(request)
    assert not manager.state['jobs']


def test_queue_expands_repeat_assignments_and_one_job_per_gpu(manager):
    result=manager.create(payload())
    assert result['count']==8
    assert manager.snapshot()['paused']
    manager.step();assert not manager.active
    manager.action('resume');manager.step()
    assert len(manager.active)==2
    jobs=[row[0] for row in manager.active.values()]
    assert {j['port'] for j in jobs}=={11800,11900}
    assert len({j['gpu'] for j in jobs})==2
    for job in jobs:
        command=manager.command(job)
        assert command[2]==str(ROOT/'tools/rtb_native.py')
        assert '--follow-ego' in command and '--existing-carla' not in command
    assert manager.snapshot()['remaining']==8
    assert manager.snapshot()['eta_seconds'] is None


def test_existing_server_is_serialized_across_gpu_choices(manager):
    data=payload();data.update(mode='existing',base_port=2000)
    manager.create(data);manager.action('resume');manager.step()
    assert len(manager.active)==1
    job=next(iter(manager.active.values()))[0]
    assert '--existing-carla' in manager.command(job)


def test_cancel_pending_stop_running_and_preserve_final_interrupted_status(manager):
    manager.create(payload());manager.action('resume');manager.step()
    pending=next(j for j in manager.state['jobs'] if j['status']=='pending')
    manager.action('cancel',[pending['id']]);assert pending['status']=='cancelled'
    job,process,_=next(iter(manager.active.values()))
    folder=manager.outputs/job['model']/'RTB085_native_test'
    folder.mkdir(parents=True)
    (manager.directory/('launcher_'+job['id']+'.log')).write_text('RESULT_DIRECTORY='+str(folder)+'\n')
    manager.action('stop',[job['id']])
    assert job['status']=='stopping'
    assert json.loads((folder/'stop_request.json').read_text())['reason']=='user_interrupt'
    process.code=130;manager.step()
    assert job['status']=='interrupted' and job['finished_at']
    assert pending['status']=='cancelled'


def test_completed_and_route_failed_are_distinct_and_eta_uses_observed_wall_time(manager):
    manager.create(dict(models=['transfuser_garage'],scenes=['RTB085'],repeats=2,mode='managed',gpu='0',base_port=11800))
    manager.action('resume');manager.step()
    job,process,_=next(iter(manager.active.values()))
    folder=manager.outputs/job['model']/'RTB085_native_test';make_run(folder,False,status='failed')
    atomic_json(folder/'leaderboard_run_summary.json',dict(status='failed',termination_reason='ego_stalled'))
    atomic_json(manager.directory/('result_'+job['id']+'.json'),dict(output=str(folder)))
    job['started_at']=time.time()-100;process.code=0
    manager.step()
    assert job['status']=='failed' and job['returncode']==0
    snapshot=manager.snapshot()
    assert snapshot['remaining']==1 and 95<snapshot['eta_seconds']<105


def test_unknown_parameters_and_overlapping_gpu_ids_rejected(manager):
    data=payload();data['models']=['unknown']
    with pytest.raises(ValueError):manager.create(data)
    data=payload();data['repeats']=0
    with pytest.raises(ValueError):manager.create(data)
    data=payload();data['assignments']['transfuser_garage']='999'
    with pytest.raises(ValueError):manager.create(data)


def make_run(folder,success=True,status='completed'):
    folder.mkdir(parents=True)
    frames=[dict(frame=i+1,time=i*.05,collisions=[],ego=dict(location=[100. if success else 10.,0.,0.],
        rotation=[0.,0.,0.],velocity=[0.,0.,0.],speed_mps=0.,control=dict(throttle=0.,brake=0.,steer=0.))) for i in range(3)]
    summary=dict(status=status,termination_reason='user_interrupt' if status=='interrupted' else 'ego_reached_goal' if success else 'ego_stalled',scene_id='RTB085')
    cfg=dict(scenario_id='RTB085',ego_mode='agent_ego',reference_trajectory=[[0.,0.,0.],[100.,0.,0.]],runtime_summary=summary,
        capability_vector=dict(ego_action=dict(Keeping=1),hazard_type=dict(adverse_weather=1)))
    metrics=evaluate_leaderboard(frames,cfg)
    atomic_json(folder/'leaderboard_metrics.json',metrics)
    atomic_json(folder/'leaderboard_scenario_config.json',cfg)
    atomic_json(folder/'leaderboard_run_summary.json',summary)
    atomic_json(folder/'exit.json',dict(returncode=130 if status=='interrupted' else 0))
    (folder/'leaderboard_frame_log.jsonl').write_text(''.join(json.dumps(f)+'\n' for f in frames))
    return metrics


def test_result_mean_keeps_observed_failures_excludes_manual_interrupt_and_uses_sample_sd(tmp_path,monkeypatch):
    import rtb_web.results as results
    import rtb_web.server as server
    monkeypatch.setattr(results,'render_report',lambda result,target:None)
    monkeypatch.setattr(server,'generate_report',results.build_report)
    folders=[tmp_path/'outputs/transfuser_garage'/('RTB085_native_'+str(i)) for i in range(3)]
    make_run(folders[0],True);make_run(folders[1],False,status='failed');make_run(folders[2],True,status='interrupted')
    report=build_report(folders,tmp_path/'analysis','transfuser_garage','RTB085')
    assert report['valid_runs']==2 and len(report['excluded_runs'])==1
    passed=next(r for r in report['metrics'] if r['metric']=='scenario_pass')
    assert passed['mean']==.5 and passed['std']==pytest.approx(2**-.5)
    assert report['passability']['overall_scenario_pass_rate']==.5
    assert (tmp_path/'analysis/source_data.csv').is_file()
    assert all('legacy' not in r['display_name'].lower() for r in report['metrics'])


def test_manual_stop_fallback_never_leaves_a_valid_score(tmp_path):
    out=tmp_path/'transfuser_garage/RTB085_native_x';make_run(out)
    record=dict(scene='RTB085',returncode=0)
    record_interruption(out,record)
    metrics=json.loads((out/'leaderboard_metrics.json').read_text())
    assert not metrics['scoring_valid']
    assert not metrics['metrics']['scenario_pass']['details']['valid']
    assert metrics['metrics']['scenario_pass']['score']==0
    assert json.loads((out/'leaderboard_run_summary.json').read_text())['status']=='interrupted'
    assert record['returncode']==130


def test_http_local_token_and_safe_artifacts(manager):
    console=Console(manager)
    server=ThreadingHTTPServer(('127.0.0.1',0),handler(console))
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    base='http://127.0.0.1:'+str(server.server_port)
    try:
        assert b'RoadTailBench' in urlopen(base).read()
        assert len(json.load(urlopen(base+'/api/config'))['scenes'])==108
        assert 'expert_replay' in {item['id'] for item in json.load(urlopen(base+'/api/config'))['models']}
        request=Request(base+'/api/queue',data=b'{"action":"resume"}',headers={'Content-Type':'application/json'},method='POST')
        with pytest.raises(HTTPError) as error:urlopen(request)
        assert error.value.code==403
        request.add_header('X-RTB-Token',console.token)
        assert json.load(urlopen(request))['ok']
        folder=manager.outputs/'expert_replay/RTB085_native_http'
        make_run(folder)
        delete=Request(base+'/api/delete-run',data=json.dumps(dict(model='expert_replay',run_id=folder.name)).encode(),
            headers={'Content-Type':'application/json','X-RTB-Token':console.token},method='POST')
        assert json.load(urlopen(delete))['deleted'] and not folder.exists()
        item=json.load(urlopen(base+'/api/trash'))[0]
        restore=Request(base+'/api/restore-run',data=json.dumps(dict(model='expert_replay',trash_id=item['trash_id'])).encode(),
            headers={'Content-Type':'application/json','X-RTB-Token':console.token},method='POST')
        assert json.load(urlopen(restore))['restored'] and folder.exists()
        with pytest.raises(HTTPError):urlopen(base+'/artifact/nope/../../config/system.json')
    finally:server.shutdown();server.server_close()


def test_readonly_telemetry_does_not_tick_or_control_and_updates_while_worker_is_busy(tmp_path,monkeypatch):
    from types import SimpleNamespace as S
    def actor():return S(is_alive=True,get_transform=lambda:S(location=S(x=2.,y=3.,z=4.),rotation=S(yaw=90.)),
        get_velocity=lambda:S(x=1.,y=0.,z=0.),get_control=lambda:S(throttle=.2,brake=0.,steer=.1))
    calls=[]
    world=S(get_actor=lambda id:actor(),get_snapshot=lambda:S(frame=10,find=lambda id:object(),timestamp=S(elapsed_seconds=.5)))
    client=S(set_timeout=lambda value:None,get_world=lambda:world)
    monkeypatch.setitem(sys.modules,'carla',S(Client=lambda *args:client))
    observer=EgoTelemetry(tmp_path,'127.0.0.1',2000,7)
    observer.start()
    deadline=time.monotonic()+3
    while not (tmp_path/'live_state.json').exists() and time.monotonic()<deadline:time.sleep(.02)
    data=json.loads((tmp_path/'live_state.json').read_text())
    assert data['speed_kmh']==3.6 and data['position']==[2.,3.,4.]
    observer.close('interrupted','user_interrupt')
    assert json.loads((tmp_path/'live_state.json').read_text())['phase']=='finished'


def test_native_launcher_stop_request_signals_real_child_and_saves_interrupted_evidence(tmp_path,monkeypatch):
    """Exercise real OS process shutdown without importing CARLA or any model."""
    import contextlib
    import os
    import subprocess
    from types import SimpleNamespace as S
    import rtb_native.launcher as launcher
    import rtb_native.simulator as simulator
    bench=tmp_path/'bench';engine=tmp_path/'config/carla';engine.mkdir(parents=True)
    for name in ('Engine.ini','DefaultEngine.ini'):(engine/name).write_text('')
    zoo=tmp_path/'zoo';(zoo/'models/Bench2DriveZoo').mkdir(parents=True)
    monkeypatch.setattr(launcher,'BENCH',bench);monkeypatch.setattr(launcher,'ZOO',zoo)
    monkeypatch.setattr(launcher,'scene_files',lambda scene:dict(metadata=tmp_path/'metadata.json'))
    atomic_json(tmp_path/'metadata.json',dict(town='RTB085',scenario_id='RTB085',road_speed_limit_kmh=60.))
    monkeypatch.setattr(launcher,'model_spec',lambda model,out:{})
    monkeypatch.setattr(launcher,'environment',lambda *args:(sys.executable,dict(os.environ)))
    monkeypatch.setattr(launcher,'system_config',lambda:dict(carla_root='/unused'))
    monkeypatch.setattr(launcher,'prepare_resources',lambda *args,**kwargs:dict(uuid='GPU-fake',graphics_adapter=0))
    monkeypatch.setattr(launcher,'ResourceLease',lambda *args:contextlib.nullcontext())
    cleaned=[]
    class FakeSimulator:
        def __init__(self,*args):self.process=S(poll=lambda:None);self.system={}
        def start(self):return dict(pid=0)
        def ready(self,*args,**kwargs):pass
        def close(self):cleaned.append(True)
    monkeypatch.setattr(simulator,'Simulator',FakeSimulator)
    worker=tmp_path/'fake_worker.py'
    worker.write_text('''import json,signal,time
from pathlib import Path
def stop(*args):
    Path('leaderboard_run_summary.json').write_text(json.dumps({'status':'interrupted','termination_reason':'user_interrupt','ticks':3}))
    raise SystemExit(130)
signal.signal(signal.SIGINT,stop)
Path('ready').touch()
while True:time.sleep(.02)
''')
    real_popen=subprocess.Popen
    threads=[]
    def spawn(command,**kwargs):
        process=real_popen([sys.executable,'-B',str(worker)],**kwargs)
        out=Path(kwargs['cwd'])
        def request():
            deadline=time.monotonic()+5
            while not (out/'ready').exists() and time.monotonic()<deadline:time.sleep(.01)
            atomic_json(out/'stop_request.json',dict(reason='user_interrupt'))
        thread=threading.Thread(target=request);thread.start();threads.append(thread)
        return process
    monkeypatch.setattr(launcher.subprocess,'Popen',spawn)
    args=S(model='transfuser_garage',gpu='0',port=11800,dry_run=False,cpu_threads=4,wall_timeout=10,
        diagnostic_ticks=0,min_free_memory_mib=0,max_used_memory_mib=0,min_disk_free_gib=0)
    assert launcher.run_one(args,'RTB085')==130
    for thread in threads:thread.join()
    out=next((bench/'outputs/transfuser_garage').iterdir())
    summary=json.loads((out/'leaderboard_run_summary.json').read_text())
    assert summary['status']=='interrupted' and summary['ticks']==3 and not summary['scoring_valid']
    assert json.loads((out/'exit.json').read_text())['returncode']==130
    assert cleaned==[True]


def test_background_report_api_writes_only_model_subfolder(manager,monkeypatch):
    import rtb_web.results as results
    monkeypatch.setattr(results,'render_report',lambda result,target:None)
    folder=manager.outputs/'transfuser_garage/RTB085_native_test'
    make_run(folder)
    console=Console(manager)
    created=console.report(dict(model='transfuser_garage',scene='RTB085',run_ids=[folder.name]))
    deadline=time.monotonic()+5
    while console.reports[created['id']]['status']=='running' and time.monotonic()<deadline:time.sleep(.02)
    report=console.reports[created['id']]
    assert report['status']=='completed'
    path=Path(report['path'])
    assert path.parent.parent==manager.outputs/'transfuser_garage/_analysis'
    assert (path/'summary.json').is_file()


def test_additive_completion_review_keeps_raw_score_and_lifecycle_guard(tmp_path):
    from rtb_web.results import run_record
    import hashlib
    folder=tmp_path/'transfuser_garage/RTB085_native_review';make_run(folder,False,status='failed')
    review=folder.parent/'_analysis/native_terminal_tolerance_v1'/folder.name
    review.mkdir(parents=True)
    metrics=json.loads((folder/'leaderboard_metrics.json').read_text())
    metrics['metrics']['route_completion']['score']=1.
    atomic_json(review/'leaderboard_metrics.json',metrics)
    atomic_json(review/'leaderboard_run_summary.json',json.loads((folder/'leaderboard_run_summary.json').read_text()))
    names=['leaderboard_metrics.json','leaderboard_run_summary.json','leaderboard_scenario_config.json','exit.json']
    atomic_json(review/'completion_review.json',dict(source_run=str(folder.resolve()),
        source_sha256={name:hashlib.sha256((folder/name).read_bytes()).hexdigest() for name in names}))
    record=run_record(folder)
    assert record['reviewed'] and record['metrics']['route_completion']==1.
    assert json.loads((folder/'leaderboard_metrics.json').read_text())['metrics']['route_completion']['score']==.1
    atomic_json(folder/'stop_request.json',dict(reason='user_interrupt'))
    assert not run_record(folder)['valid'] and not run_record(folder)['reviewed']
