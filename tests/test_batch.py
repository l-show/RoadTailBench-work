"""Scheduler/resource behavior tests with CPU-only worker processes, never CARLA."""
import argparse
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rtb_batch import build_plan, execute_queue, reset_for_resume, process_identity, validate_attempt
from rtb_resources import ResourceLease, check_gpu, check_ports, parse_vulkan_devices, resolve_gpu


DEVICES = [dict(index=2, uuid='GPU-aaaa', name='Card A', free_mib=20000, used_mib=100),
           dict(index=5, uuid='GPU-bbbb', name='Card B', free_mib=16000, used_mib=50)]
LABELS = {'a': 'Model A', 'b': 'Model B'}


def options(**kwargs):
    result = dict(scenes='RTB099,RTB085', port_step=100, base_port=11800,
                  assign=[], gpus=None, models=None)
    result.update(kwargs)
    return argparse.Namespace(**result)


def plan_options():
    return dict(cpu_threads=2, wall_timeout=10, diagnostic_ticks=0,
                min_free_memory_mib=8000, max_used_memory_mib=1000,
                min_disk_free_gib=1, record_video=False, fail_fast=False)


def test_nonconsecutive_cards_and_pinned_queues():
    plan = build_plan(options(assign=['5=b', '2=a', 'GPU-bbbb=a']), DEVICES, LABELS)
    assert [(l['gpu_uuid'], l['port']) for l in plan['lanes']] == [('GPU-bbbb', 11800), ('GPU-aaaa', 11900)]
    assert [j['lane'] for j in plan['jobs']] == [0, 0, 1, 1, 0, 0]
    with pytest.raises(ValueError, match='same physical device'):
        build_plan(options(gpus='2,GPU-aaaa', models='a'), DEVICES, LABELS)
    with pytest.raises(ValueError, match='Unknown GPU'):
        build_plan(options(assign=['0=a']), DEVICES, LABELS)
    with pytest.raises(ValueError, match='explicit scene'):
        build_plan(options(assign=['2=a'], scenes='RTB001-RTB010'), DEVICES, LABELS)


def test_gpu_vulkan_order_can_differ_from_cuda_order():
    data = '''Devices:
GPU0:
 deviceUUID = bbbb
GPU1:
 deviceUUID = aaaa
GPU2:
 deviceName = CPU
'''
    mapping = {d['uuid']: d['adapter'] for d in parse_vulkan_devices(data)}
    assert mapping[resolve_gpu('2', DEVICES)['uuid']] == 1
    assert mapping[resolve_gpu('5', DEVICES)['uuid']] == 0
    with pytest.raises(RuntimeError, match='already uses'):
        check_gpu(dict(DEVICES[0], used_mib=6000), 8192, 1024)
    with pytest.raises(RuntimeError, match='only'):
        check_gpu(dict(DEVICES[0], free_mib=1000), 8192, 1024)


def test_all_three_ports_and_overlapping_leases():
    # Test a listener on the traffic-manager port, not just RPC.
    with socket.socket() as listener:
        listener.bind(('0.0.0.0', 0))
        port = listener.getsockname()[1] - 4
        listener.listen()
        with pytest.raises(RuntimeError, match='unavailable'):
            check_ports(port)
    with ResourceLease('GPU-test-a', 41000):
        with pytest.raises(RuntimeError, match='holds resource'):
            with ResourceLease('GPU-test-a', 42000):
                pass
        with pytest.raises(RuntimeError, match='holds resource'):
            with ResourceLease('GPU-test-b', 41001):
                pass
    with ResourceLease('GPU-test-a', 41000):
        pass


def test_native_reusable_probe_accepts_closed_time_wait_but_rejects_live_tcp_udp():
    server=socket.socket()
    server.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    server.bind(('127.0.0.1',0));port=server.getsockname()[1];server.listen()
    client=socket.create_connection(('127.0.0.1',port));connection,_=server.accept()
    connection.shutdown(socket.SHUT_WR);client.recv(1);client.close();connection.close();server.close()
    with pytest.raises(RuntimeError,match='unavailable'):check_ports(port)
    check_ports(port,reuse_tcp=True)
    for offset in (0,1,4):
        for kind in (socket.SOCK_STREAM,socket.SOCK_DGRAM):
            with socket.socket(socket.AF_INET,kind) as occupied:
                if kind==socket.SOCK_STREAM:occupied.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
                occupied.bind(('127.0.0.1',port+offset))
                if kind==socket.SOCK_STREAM:occupied.listen()
                with pytest.raises(RuntimeError,match='unavailable'):check_ports(port,reuse_tcp=True)


WORKER = r'''
import json,sys,time
from pathlib import Path
folder,report,gpu,scene,model,fail=sys.argv[1:]
out=Path(folder);out.mkdir()
start=time.time();time.sleep(0.12)
code=1 if fail=='yes' else 0
(out/'exit.json').write_text(json.dumps({'returncode':code}))
(out/'leaderboard_run_summary.json').write_text(json.dumps({'termination_reason':'diagnostic_window'}))
(out/'leaderboard_metrics.json').write_text('{}')
(out/'timing.json').write_text(json.dumps({'start':start,'end':time.time(),'gpu':gpu}))
Path(report).write_text(json.dumps({'output':str(out)}))
sys.exit(code)
'''


def worker_runner(tmp_path, fail_scene=None):
    def runner(cmd, **kwargs):
        def value(flag):
            return cmd[cmd.index(flag) + 1]
        report = value('--result-report')
        out = tmp_path / (Path(report).stem + '_result')
        worker = [sys.executable, '-B', '-c', WORKER, str(out), report,
                  value('--gpu'), value('--scenes'), value('--model'),
                  'yes' if value('--scenes') == fail_scene else 'no']
        return subprocess.Popen(worker, **kwargs)
    return runner


def test_real_subprocess_concurrency_lane_isolation_and_resume(tmp_path):
    plan = build_plan(options(assign=['2=a', '5=b']), DEVICES, LABELS)
    plan['options'] = plan_options()
    assert execute_queue(plan, tmp_path, tmp_path, runner=worker_runner(tmp_path, 'RTB085'), poll_interval=0.01) == 1
    assert [j['status'] for j in plan['jobs']] == ['succeeded', 'failed', 'succeeded', 'failed']
    timings = []
    for job in plan['jobs']:
        timings.append(json.loads((Path(job['attempts'][-1]['output'])/'timing.json').read_text()))
    # Independent GPU jobs overlap, while each GPU's next scene waits for its previous scene.
    assert timings[0]['start'] < timings[2]['end'] and timings[2]['start'] < timings[0]['end']
    assert timings[1]['start'] >= timings[0]['end']
    assert timings[3]['start'] >= timings[2]['end']
    reset_for_resume(plan)
    assert [j['status'] for j in plan['jobs']] == ['succeeded', 'pending', 'succeeded', 'pending']
    assert execute_queue(plan, tmp_path, tmp_path, runner=worker_runner(tmp_path), poll_interval=0.01) == 0
    assert [len(j['attempts']) for j in plan['jobs']] == [1, 2, 1, 2]
    # Success is artifact/exit validation, never a claim of safe route completion.
    assert all(validate_attempt(j['attempts'][-1]) for j in plan['jobs'])


def test_fail_fast_does_not_launch_later_pending_jobs(tmp_path):
    plan = build_plan(options(assign=['2=a']), DEVICES, LABELS)
    plan['options'] = dict(plan_options(), fail_fast=True)
    assert execute_queue(plan, tmp_path, tmp_path, runner=worker_runner(tmp_path, 'RTB099'), poll_interval=0.01) == 1
    assert [j['status'] for j in plan['jobs']] == ['failed', 'pending']


def test_resume_refuses_live_launcher_and_retries_missing_artifacts(tmp_path):
    plan = build_plan(options(assign=['2=a']), DEVICES, LABELS)
    job = plan['jobs'][0]
    job.update(status='running', attempts=[dict(pid=os.getpid(), start_ticks=process_identity(os.getpid()))])
    with pytest.raises(RuntimeError, match='live launcher'):
        reset_for_resume(plan)
    job.update(status='succeeded', attempts=[dict(returncode=0, output=str(tmp_path/'missing'))])
    reset_for_resume(plan)
    assert job['status'] == 'pending'


def test_interrupt_terminates_active_children_and_saves_state(tmp_path):
    plan = build_plan(options(assign=['2=a', '5=b']), DEVICES, LABELS)
    plan['options'] = plan_options()
    children = []

    def runner(cmd, **kwargs):
        if children:
            raise KeyboardInterrupt()
        proc = subprocess.Popen([sys.executable, '-B', '-c', 'import time;time.sleep(30)'], **kwargs)
        children.append(proc)
        return proc

    with pytest.raises(KeyboardInterrupt):
        execute_queue(plan, tmp_path, tmp_path, runner=runner, poll_interval=0.01)
    assert children[0].poll() is not None
    saved = json.loads((tmp_path/'batch.json').read_text())
    assert saved['status'] == 'interrupted'
    assert saved['jobs'][0]['status'] == 'interrupted'


def test_launcher_records_readiness_failure_and_cleans_its_simulator(tmp_path, monkeypatch):
    import contextlib
    import os
    import rtb
    import rtb_native.launcher as launcher
    import rtb_native.simulator as simulator
    stopped=[]
    class FakeSimulator:
        def __init__(self,*args): self.system={}
        def start(self): return {'pid':123}
        def ready(self,*args,**kwargs): raise RuntimeError('simulator did not become ready')
        def close(self): stopped.append(123)
    monkeypatch.setattr(simulator,'Simulator',FakeSimulator)
    monkeypatch.setattr(launcher,'model_spec',lambda *a:{})
    monkeypatch.setattr(launcher,'system_config',lambda:dict(carla_root='/test/carla'))
    monkeypatch.setattr(launcher,'environment',lambda *a:(sys.executable,dict(os.environ)))
    monkeypatch.setattr(launcher,'prepare_resources',lambda *a,**k:dict(uuid='GPU-test',graphics_adapter=1))
    monkeypatch.setattr(launcher,'ResourceLease',lambda *a:contextlib.nullcontext())
    report=tmp_path/'report.json'
    code=rtb.main(['run','--model','transfuser_garage','--scenes','RTB099',
                   '--output-root',str(tmp_path/'runs'),'--result-report',str(report)])
    assert code==1 and stopped==[123]
    result=json.loads(report.read_text())
    assert result['returncode']==1
    assert 'simulator did not become ready' in result['error']
    assert json.loads((Path(result['output'])/'exit.json').read_text())['returncode']==1


def test_pool_executes_every_combination_once_and_reuses_available_lanes(tmp_path):
    plan = build_plan(options(gpus='2,5', models='a,b'), DEVICES, LABELS)
    plan['options'] = plan_options()
    assert execute_queue(plan, tmp_path, tmp_path, runner=worker_runner(tmp_path), poll_interval=0.01) == 0
    assert {(j['model'],j['scene']) for j in plan['jobs']} == {('a','RTB099'),('a','RTB085'),('b','RTB099'),('b','RTB085')}
    by_gpu = {}
    for job in plan['jobs']:
        last = job['attempts'][-1]
        by_gpu.setdefault(last['gpu_uuid'], []).append(json.loads((Path(last['output'])/'timing.json').read_text()))
    assert len(by_gpu) == 2
    for intervals in by_gpu.values():
        intervals.sort(key=lambda x: x['start'])
        assert all(a['end'] <= b['start'] for a,b in zip(intervals,intervals[1:]))
