"""Process-isolated multi-GPU scene queue for the unified rtb.py launcher."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

from rtb_resources import discover_gpus, resolve_gpu, graphics_adapters, prepare_resources, port_group


def atomic_save(path, value):
    path = Path(path)
    temporary = path.with_name(path.name + '.writing')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')
    temporary.replace(path)


def parse_scenes(value):
    import re
    scenes = value.replace(',', ' ').upper().split()
    if not scenes or any(not re.fullmatch(r'RTB\d{3,}E?', s) for s in scenes):
        raise ValueError('Use explicit scene IDs, e.g. RTB099,RTB085; ranges are unsupported')
    if len(scenes) != len(set(scenes)):
        raise ValueError('Repeated scene ID in selection')
    return scenes


def build_plan(args, devices, labels):
    scenes = parse_scenes(args.scenes)
    if args.port_step < 5:
        raise ValueError('--port-step must be at least 5 to separate CARLA port groups')
    if args.assign and (args.gpus or args.models):
        raise ValueError('Choose --assign mappings OR --gpus with --models')
    lanes, jobs = [], []

    def lane_for(selector):
        device = resolve_gpu(selector, devices)
        existing = next((lane for lane in lanes if lane['gpu_uuid'] == device['uuid']), None)
        if existing:
            return existing
        lane = dict(id=len(lanes), gpu_uuid=device['uuid'], gpu_index=device['index'],
                    gpu_name=device['name'], port=args.base_port + len(lanes) * args.port_step)
        port_group(lane['port'])
        lanes.append(lane)
        return lane

    if args.assign:
        seen = set()
        for assignment in args.assign:
            if '=' not in assignment:
                raise ValueError('--assign requires GPU=MODEL')
            selector, model = assignment.split('=', 1)
            if model not in labels:
                raise ValueError('Unknown model: ' + model)
            lane = lane_for(selector)
            if (lane['id'], model) in seen:
                raise ValueError('Duplicate GPU/model assignment: ' + assignment)
            seen.add((lane['id'], model))
            for scene in scenes:
                jobs.append(dict(model=model, scene=scene, lane=lane['id']))
        mode = 'pinned'
    else:
        if not args.gpus or not args.models:
            raise ValueError('Specify --assign GPU=MODEL or --gpus GPU_LIST --models MODEL_LIST')
        selectors = [str(d['index']) for d in devices] if args.gpus == 'all' else args.gpus.split(',')
        for selector in selectors:
            previous = len(lanes)
            lane_for(selector.strip())
            if len(lanes) == previous:
                raise ValueError('GPU list contains the same physical device more than once')
        models = args.models.split(',')
        if len(set(models)) != len(models) or any(m not in labels for m in models):
            raise ValueError('--models must contain unique registered model names')
        for model in models:
            for scene in scenes:
                jobs.append(dict(model=model, scene=scene, lane=None))
        mode = 'pool'
    for i, job in enumerate(jobs):
        job.update(id=i, status='pending', attempts=[])
    return dict(schema_version=1, mode=mode, lanes=lanes, jobs=jobs)


def validate_attempt(attempt):
    if attempt.get('returncode') != 0 or not attempt.get('output'):
        return False
    out = Path(attempt['output'])
    try:
        exit_record = json.loads((out / 'exit.json').read_text())
        summary = json.loads((out / 'leaderboard_run_summary.json').read_text())
        metrics = json.loads((out / 'leaderboard_metrics.json').read_text())
        return exit_record.get('returncode') == 0 and isinstance(summary, dict) and isinstance(metrics, dict)
    except (OSError, ValueError):
        return False


def process_identity(pid):
    try:
        return Path('/proc/%s/stat' % pid).read_text().rsplit(')', 1)[1].split()[19]
    except (OSError, IndexError):
        return None


def reset_for_resume(plan):
    for job in plan['jobs']:
        if job['status'] == 'running' and job['attempts']:
            last = job['attempts'][-1]
            if last.get('pid') and last.get('start_ticks') == process_identity(last['pid']):
                raise RuntimeError('Job %s still has a live launcher PID %s; do not resume concurrently' % (job['id'], last['pid']))
        if job['status'] != 'succeeded' or not job['attempts'] or not validate_attempt(job['attempts'][-1]):
            job['status'] = 'pending'
    plan['status'] = 'pending'


def child_command(root, lane, job, options, report):
    cmd = [sys.executable, '-B', str(root / 'tools/rtb_native.py'), 'run', '--model', job['model'],
           '--scenes', job['scene'], '--gpu', lane['gpu_uuid'], '--port', str(lane['port']),
           '--result-report', str(report)]
    for flag in ('cpu_threads', 'wall_timeout', 'diagnostic_ticks', 'min_free_memory_mib',
                 'max_used_memory_mib', 'min_disk_free_gib'):
        cmd += ['--' + flag.replace('_', '-'), str(options[flag])]
    if options.get('record_video'):
        raise ValueError('Native observer video is not supported; omit --record-video')
    if 'ego_stabilization_ticks' in options:
        cmd += ['--ego-stabilization-ticks',str(options['ego_stabilization_ticks'])]
    for flag in ('max_speed_kmh','max_reference_distance_m','goal_tolerance_m'):
        if flag in options:cmd += ['--'+flag.replace('_','-'),str(options[flag])]
    if options.get('save_input_images'):cmd.append('--save-input-images')
    if options.get('windowed'):cmd.append('--windowed')
    return cmd


def execute_queue(plan, directory, root, runner=None, poll_interval=0.25):
    """At most one active subprocess per lane; all model imports stay in children."""
    runner = runner or subprocess.Popen
    active = {}
    stop_new = False
    manifest = directory / 'batch.json'
    plan['status'] = 'running'
    plan['scheduler_pid'] = os.getpid()
    plan['scheduler_start_ticks'] = process_identity(os.getpid())
    atomic_save(manifest, plan)

    def finish(lane_id, interrupted=False):
        proc, handle, job, attempt = active.pop(lane_id)
        handle.close()
        attempt['returncode'] = proc.returncode
        attempt['finished_at'] = time.time()
        try:
            report = json.loads(Path(attempt['report']).read_text())
            attempt['output'] = report.get('output')
            attempt['launcher_report'] = report
        except (OSError, ValueError):
            attempt['error'] = 'Launcher result report missing; inspect launcher log'
        valid = validate_attempt(attempt)
        job['status'] = 'interrupted' if interrupted else ('succeeded' if valid else 'failed')
        print('BATCH_JOB %s gpu=%s model=%s scene=%s status=%s output=%s' %
              (job['id'], attempt['gpu_uuid'], job['model'], job['scene'], job['status'], attempt.get('output')), flush=True)
        atomic_save(manifest, plan)
        return valid

    try:
        while True:
            for lane_id, (proc, handle, job, attempt) in list(active.items()):
                if proc.poll() is not None:
                    if not finish(lane_id) and plan['options']['fail_fast']:
                        stop_new = True
            for lane in plan['lanes']:
                if stop_new or lane['id'] in active:
                    continue
                job = next((j for j in plan['jobs'] if j['status'] == 'pending' and
                            (j['lane'] is None or j['lane'] == lane['id'])), None)
                if job is None:
                    continue
                number = len(job['attempts']) + 1
                stem = 'job_%04d_attempt_%02d' % (job['id'], number)
                report = directory / (stem + '.json')
                log = directory / (stem + '.log')
                cmd = child_command(root, lane, job, plan['options'], report)
                attempt = dict(gpu_uuid=lane['gpu_uuid'], port=lane['port'], started_at=time.time(),
                               report=str(report), log=str(log), command=cmd)
                job['attempts'].append(attempt)
                job['status'] = 'running'
                atomic_save(manifest, plan)
                handle = log.open('x')
                try:
                    proc = runner(cmd, cwd=root, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
                except OSError as exc:
                    handle.close()
                    attempt.update(error=str(exc), returncode=1, finished_at=time.time())
                    job['status'] = 'failed'
                    if plan['options']['fail_fast']:
                        stop_new = True
                    atomic_save(manifest, plan)
                    continue
                attempt.update(pid=proc.pid, start_ticks=process_identity(proc.pid))
                active[lane['id']] = (proc, handle, job, attempt)
                atomic_save(manifest, plan)
                print('BATCH_START job=%s gpu=%s model=%s scene=%s port=%s log=%s' %
                      (job['id'], lane['gpu_uuid'], job['model'], job['scene'], lane['port'], log), flush=True)
            if not active and (stop_new or not any(j['status'] == 'pending' for j in plan['jobs'])):
                break
            time.sleep(poll_interval)
    except BaseException:
        # SIGTERM/KeyboardInterrupt reaches each launcher, whose finally block cleans its CARLA/evaluator.
        for proc, handle, job, attempt in active.values():
            if proc.poll() is None:
                proc.terminate()
        deadline = time.monotonic() + 60
        while active and time.monotonic() < deadline:
            for lane_id, (proc, handle, job, attempt) in list(active.items()):
                if proc.poll() is not None:
                    finish(lane_id, interrupted=True)
            if active:
                time.sleep(0.1)
        for lane_id, (proc, handle, job, attempt) in list(active.items()):
            proc.kill()
            proc.wait()
            finish(lane_id, interrupted=True)
        plan['status'] = 'interrupted'
        atomic_save(manifest, plan)
        raise
    plan['status'] = 'finished' if all(j['status'] == 'succeeded' for j in plan['jobs']) else 'incomplete'
    plan['finished_at'] = time.time()
    atomic_save(manifest, plan)
    return 0 if plan['status'] == 'finished' else 1


