"""Persistent local queue. Each task is one native attempt on a selected GPU."""
import copy
import fcntl
import json
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import threading
import time
import uuid

from rtb_native.configuration import ROOT, BENCH, EVALUATORS as LABELS
from rtb_native.telemetry import atomic_json
from rtb_resources import discover_gpus, port_group, resolve_gpu
from .results import read_json, run_record
from rtb_native.progress import resolve_render_mode
from rtb_native.run_limits import validate_limit
from rtb_native.goal import validate_goal_tolerance

DISPLAY_NAMES = dict(transfuser_garage='TransFuser++', sparsedrive_v2='SparseDrive v2',
    lmdrive='LMDrive', uniad='UniAD · Bench2Drive', vad_b2d='VAD · Bench2Drive', original_uniad='UniAD v2 · 本地适配',
    expert_replay='专家完整脚本 / Expert replay')

TERMINAL = {'completed', 'failed', 'interrupted', 'cancelled', 'diagnostic', 'carla_unavailable', 'skipped'}


def scene_catalog():
    values = []
    for path in sorted((BENCH / 'metadata').glob('RTB*.json')):
        data = read_json(path)
        values.append(dict(id=path.stem, region=data.get('scene_type', '未分类'),
            behaviors=sorted(set(data.get('ego_actions', []))), hazards=sorted(set(data.get('hazard_labels', []))),
            town=data.get('town'), length_m=data.get('trajectory_length_m')))
    return values


class QueueManager:
    def __init__(self, state_dir, outputs=None, popen=None, gpu_discovery=None):
        self.directory = Path(state_dir)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.lock_handle = (self.directory / 'server.lock').open('a+')
        fcntl.flock(self.lock_handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.outputs = Path(outputs or BENCH / 'outputs')
        self.popen, self.discover = popen or subprocess.Popen, gpu_discovery or discover_gpus
        self.mutex = threading.RLock()
        self.state = read_json(self.directory / 'queue.json', dict(version=1, paused=True, jobs=[]))
        self.active = {}
        self.peers = []
        self.closing = threading.Event()
        # Never reattach by PID or silently retry an interrupted server session.
        for job in self.state['jobs']:
            if job['status'] in ('running', 'stopping'):
                job.update(status='interrupted', error='Web service restarted; inspect original attempt before retry', finished_at=time.time())
        self.state['paused'] = True
        self.upgrade_repetitions()
        self.save()

    def upgrade_repetitions(self):
        """Preserve every attempt; replace invalid legacy slots once, paused."""
        if self.state.get('repetition_policy') == 'valid_slots_retry5.v1':return
        original = list(self.state['jobs'])
        repaired = []
        for job in original:
            job.setdefault('slot_id', job['id'])
            job.setdefault('attempt', 1)
            if job['status'] in TERMINAL and job['status'] not in ('cancelled','interrupted','diagnostic','skipped'):
                job['scoring_valid'] = False
            if job.get('output') and job['status'] in TERMINAL:
                folder = Path(job['output'])
                if folder.is_dir():job['scoring_valid'] = run_record(folder)['valid']
                else:job['evidence_missing'] = True
            repaired.append(job)
            if job['status'] in ('failed', 'completed', 'carla_unavailable') and job.get('scoring_valid') is False and not job.get('evidence_missing'):
                retry = self.retry_job(job)
                job['retry_id'] = retry['id']
                repaired.append(retry)
        self.state['jobs'] = repaired
        self.state.update(repetition_policy='valid_slots_retry5.v1', invalid_streaks={}, skipped_scenes=[])
        self.state['repetition_migration'] = dict(at=time.time(), original_attempts=len(original),
            added_retries=len(repaired)-len(original), historical_streaks_reset=True)
        self.state.pop('scheduler_error', None)

    def retry_job(self, job):
        fields = ('batch','model','scene','repeat','gpu','gpu_index','port','mode','options',
                  'follow_ego','render_mode','save_input_images','slot_id')
        retry = {key: copy.deepcopy(job[key]) for key in fields if key in job}
        retry.update(id=uuid.uuid4().hex[:16], status='pending', created_at=time.time(),
                     retry_of=job['id'], attempt=job.get('attempt',1)+1)
        return retry

    @staticmethod
    def group_key(job):
        return '/'.join((job['batch'], job['model'], job['scene']))

    def record_attempt(self, job):
        """Valid algorithm failures consume a slot; infrastructure errors do not."""
        if job.get('stop_requested_at') or job['status'] in ('interrupted','cancelled','diagnostic'):return
        valid = bool(job.get('returncode') == 0 and not job.get('error') and job.get('output') and
                     run_record(Path(job['output']))['valid'])
        job['scoring_valid'] = valid
        key = self.group_key(job)
        streaks = self.state.setdefault('invalid_streaks', {})
        if valid:
            streaks[key] = 0
            return
        streaks[key] = streaks.get(key,0)+1
        job['consecutive_invalid'] = streaks[key]
        if streaks[key] >= 5:
            skipped = []
            for other in self.state['jobs']:
                if self.group_key(other)==key and other['status']=='pending':
                    other.update(status='skipped', reason='five_consecutive_invalid_attempts', finished_at=time.time())
                    skipped.append(other['slot_id'])
            self.state.setdefault('skipped_scenes',[]).append(dict(batch=job['batch'], model=job['model'],
                scene=job['scene'], at=time.time(), consecutive_invalid=streaks[key],
                last_attempt=job['id'], unfilled_slots=sorted(set(skipped+[job['slot_id']])),
                error=job.get('error'), output=job.get('output')))
            job['retry_exhausted'] = True
        else:
            retry = self.retry_job(job)
            job['retry_id'] = retry['id']
            self.state['jobs'].insert(self.state['jobs'].index(job)+1, retry)

    def save(self):
        atomic_json(self.directory / 'queue.json', self.state)

    def record_scheduler_error(self, exc):
        """Retain unexpected dispatcher errors and retry; never auto-pause."""
        event=dict(at=time.time(),error=str(exc),policy='continue_on_error.v1')
        self.state['scheduler_error']=str(exc)+'；异常已记录，调度将自动重试。'
        self.state['scheduler_error_count']=self.state.get('scheduler_error_count',0)+1
        with (self.directory/'scheduler_errors.jsonl').open('a') as stream:
            stream.write(json.dumps(event,ensure_ascii=False)+'\n')
        self.save()

    def devices(self):
        try:return self.discover(), None
        except Exception as exc:return [], str(exc)

    def create(self, payload):
        models = payload.get('models', [])
        scenes = payload.get('scenes', [])
        devices, error = self.devices()
        if error:raise ValueError(error)
        known_scenes = {s['id'] for s in scene_catalog()}
        if not models or len(set(models)) != len(models) or any(m not in LABELS for m in models):
            raise ValueError('请选择合法且不重复的模型')
        if not scenes or len(set(scenes)) != len(scenes) or any(s not in known_scenes for s in scenes):
            raise ValueError('请选择合法且不重复的场景')
        repeats = int(payload.get('repeats', 5))
        if not 1 <= repeats <= 100 or len(models)*len(scenes)*repeats > 10000:
            raise ValueError('重复次数1–100，一次最多创建10000个任务')
        mode = payload.get('mode', 'managed')
        if mode not in ('existing', 'managed', 'managed_windowed'):raise ValueError('无效CARLA模式')
        assignments = payload.get('assignments', {})
        base_port = int(payload.get('base_port', 2000 if mode == 'existing' else 11800))
        options = {key: int(payload.get(key, default)) for key, default in
            (('max_used_memory_mib', 0),
             ('min_free_memory_mib', 10240), ('wall_timeout', 2400), ('cpu_threads', 4),('ego_stabilization_ticks',5))}
        if not 0<=options['ego_stabilization_ticks']<=200:raise ValueError('稳定帧数必须为0–200')
        if min(options.values()) < 0 or options['wall_timeout'] < 1 or options['cpu_threads'] < 1:
            raise ValueError('无效资源或超时限制')
        for key,default in (('max_speed_kmh',150.),('max_reference_distance_m',20.)):
            options[key]=validate_limit(payload.get(key,default))
        options['goal_tolerance_m']=validate_goal_tolerance(payload.get('goal_tolerance_m',10.))
        lanes = {}
        for model in models:
            if payload.get('render_mode','auto')!='auto':raise ValueError('渲染方式由评测对象自动决定')
            device = resolve_gpu(assignments.get(model, payload.get('gpu', '0')), devices)
            if device['uuid'] not in lanes:lanes[device['uuid']] = len(lanes)
        jobs = []
        batch = uuid.uuid4().hex[:12]
        for model in models:
            device = resolve_gpu(assignments.get(model, payload.get('gpu', '0')), devices)
            port = base_port if mode == 'existing' else base_port + lanes[device['uuid']]*100
            port_group(port)
            for scene in scenes:
                for repeat in range(1, repeats+1):
                    jobs.append(dict(id=uuid.uuid4().hex[:16], batch=batch, model=model, scene=scene, repeat=repeat,
                        gpu=device['uuid'], gpu_index=device['index'], port=port, mode=mode, status='pending',
                        created_at=time.time(), options=options.copy(), follow_ego=bool(payload.get('follow_ego', True))))
                    jobs[-1].update(slot_id=jobs[-1]['id'], attempt=1)
                    jobs[-1]['render_mode']='auto'
                    jobs[-1]['save_input_images']=bool(payload.get('save_input_images',False))
        with self.mutex:
            self.state['jobs'].extend(jobs);self.save()
        return dict(batch=batch, count=len(jobs))

    def command(self, job, dry_run=False):
        command = [sys.executable, '-B', str(ROOT / 'tools/rtb_native.py'), 'run', '--model', job['model'],
            '--scenes', job['scene'], '--gpu', job['gpu'], '--port', str(job['port']),
            '--result-report', str(self.directory / ('result_'+job['id']+'.json'))]
        command += ['--output-root', str(self.outputs.resolve())]
        command.append('--preflight-run')
        command += ['--render-mode','auto']
        for key, value in job['options'].items():command += ['--'+key.replace('_','-'), str(value)]
        if 'ego_stabilization_ticks' not in job['options']:command += ['--ego-stabilization-ticks','5']
        if job.get('save_input_images'):command.append('--save-input-images')
        if job['mode'] == 'existing':command.append('--existing-carla')
        if job['mode'] == 'managed_windowed':command.append('--windowed')
        command.append('--follow-ego' if job['follow_ego'] else '--no-follow-ego')
        if dry_run:command.append('--dry-run')
        return command

    def attach_outputs(self, job):
        if job.get('output'):return
        path = self.directory / ('launcher_'+job['id']+'.log')
        try:
            with path.open() as file:
                for line in file:
                    if line.startswith('RESULT_DIRECTORY='):
                        output = Path(line.strip().split('=',1)[1]).resolve()
                        if output.parent == (self.outputs / job['model']).resolve():job['output'] = str(output)
                        break
        except OSError:pass

    def compatible(self, job):
        ports = set(port_group(job['port']))
        active = list(self.active.values()) + [row for peer in self.peers for row in peer.active.values()]
        for other, _, _ in active:
            if other['gpu'] == job['gpu'] or ports.intersection(port_group(other['port'])):
                return False
            if job['mode'] == 'existing' and other['mode'] == 'existing':
                # Existing windows may share a simulator even on different GPU selectors.
                if job['port'] == other['port']:return False
        return True

    def step(self):
        with self.mutex:
            for key, (job, process, log) in list(self.active.items()):
                self.attach_outputs(job)
                code = process.poll()
                if code is None:continue
                log.close()
                result = read_json(self.directory / ('result_'+key+'.json'))
                if result.get('output'):
                    candidate=Path(result['output']).resolve()
                    if candidate.parent == (self.outputs/job['model']).resolve():job['output']=str(candidate)
                summary = read_json(Path(job['output'])/'leaderboard_run_summary.json') if job.get('output') else {}
                final_status = summary.get('status')
                job.update(returncode=code, finished_at=time.time(),
                    status='interrupted' if job.get('stop_requested_at') else
                        final_status if final_status in TERMINAL else 'failed',
                    reason=summary.get('termination_reason'), error=result.get('error') or summary.get('error') or
                        ('Attempt cleanup failed: '+result['cleanup_error'] if result.get('cleanup_error') else None))
                if code != 0 and not job.get('error'):
                    path=self.directory/('launcher_'+key+'.log')
                    try:job['error']=path.read_text(errors='replace')[-3000:]
                    except OSError:job['error']='启动失败，请查看launcher日志'
                if job['status']=='completed' and code != 0:job['status']='failed'
                if result.get('cleanup_error'):job['cleanup_error']=result['cleanup_error']
                if job['mode']=='existing' and (result.get('existing_server_action_required') or result.get('simulator_unavailable')):
                    job['existing_server_action_required']=True
                self.record_attempt(job)
                if job.get('stop_requested_at') and job.get('output'):
                    # Launcher normally persists all scoring invalidation itself.
                    stop=Path(job['output'])/'stop_request.json'
                    atomic_json(stop,dict(requested_at=job['stop_requested_at'],reason='user_interrupt'))
                del self.active[key]
            if not self.state['paused'] and not self.closing.is_set():
                for job in list(self.state['jobs']):
                    if job['status'] != 'pending' or not self.compatible(job):continue
                    log=None
                    try:
                        log = (self.directory / ('launcher_'+job['id']+'.log')).open('x')
                        process = self.popen(self.command(job), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                             start_new_session=True)
                        job.update(status='running', started_at=time.time(), pid=process.pid)
                        self.active[job['id']] = (job, process, log)
                    except Exception as exc:
                        if log is not None:log.close()
                        job.update(status='failed',error=str(exc),finished_at=time.time(),returncode=1)
                        self.record_attempt(job)
            self.save()
            atomic_json(self.directory/'skipped_scenes.json', self.state.get('skipped_scenes',[]))

    def action(self, action, ids=None):
        with self.mutex:
            if action in ('pause', 'resume'):
                self.state['paused'] = action == 'pause'
                if action=='resume':self.state.pop('scheduler_error',None)
                self.save();return
            ids=set(ids or [])
            known={j['id'] for j in self.state['jobs']}
            if not ids or not ids.issubset(known):raise ValueError('任务不存在')
            for job in self.state['jobs']:
                if job['id'] not in ids:continue
                if action == 'cancel' and job['status'] == 'pending':
                    job.update(status='cancelled',finished_at=time.time(),reason='cancelled_before_start')
                elif action == 'stop' and job['id'] in self.active:
                    job.update(status='stopping',stop_requested_at=time.time())
                    self.attach_outputs(job)
                    if job.get('output'):
                        atomic_json(Path(job['output'])/'stop_request.json',dict(requested_at=time.time(),reason='user_interrupt'))
                    else:
                        # Only this exact launcher process, never an arbitrary PID.
                        process=self.active[job['id']][1]
                        if process.poll() is None:process.send_signal(signal.SIGINT)
                elif action not in ('cancel','stop'):raise ValueError('无效操作')
            self.save()

    def snapshot(self):
        with self.mutex:
            jobs = copy.deepcopy(self.state['jobs'])
            paused = self.state['paused']
        now=time.time()
        duration_samples={}
        for job in jobs:
            if job['status'] in TERMINAL and job.get('started_at') and job.get('finished_at') and job['status'] not in ('interrupted','cancelled'):
                duration_samples.setdefault(job['model'],[]).append(job['finished_at']-job['started_at'])
        lanes={};unknown=False
        for job in jobs:
            if job['status'] in ('pending','running','stopping'):
                samples=duration_samples.get(job['model'],[])
                if not samples:unknown=True;continue
                estimate=statistics.median(samples)
                if job.get('started_at'):estimate=max(0.,estimate-(now-job['started_at']))
                # Shared existing server serialized across GPU choices.
                lane='existing:'+str(job['port']) if job['mode']=='existing' else job['gpu']
                lanes[lane]=lanes.get(lane,0.)+estimate
        for job in jobs:
            job['command']=self.command(job)
            if job.get('output'):
                job['live']=read_json(Path(job['output'])/'live_state.json')
                job['live']['launcher']=read_json(Path(job['output'])/'launcher_state.json')
                if job['live']:job['live']['age_seconds']=now-job['live'].get('updated_at',now)
        counts={status:sum(j['status']==status for j in jobs) for status in TERMINAL|{'pending','running','stopping'}}
        return dict(paused=paused,jobs=jobs,counts=counts,total=len(jobs),
            scheduler_error=self.state.get('scheduler_error'),
            remaining=sum(counts[s] for s in ('pending','running','stopping')),
            processed=sum(counts[s] for s in TERMINAL),
            repetition_progress=self.repetition_progress(jobs), attempt_counts=self.attempt_counts(jobs),
            skipped_scenes=copy.deepcopy(self.state.get('skipped_scenes',[])),eta_seconds=max(lanes.values(),default=0.) if not unknown else None,
            eta_basis='Median observed wall time per model on this queue; includes preparation; unavailable until samples exist')

    def repetition_progress(self, jobs):
        slots = {}
        for job in jobs:
            if job.get('evidence_missing') or job.get('retired_at'):continue
            entry = slots.setdefault(job.get('slot_id',job['id']), [])
            entry.append(job)
        valid = sum(any(j.get('scoring_valid') is True and not j.get('result_deleted') for j in group) for group in slots.values())
        pending = sum(not any(j.get('scoring_valid') is True and not j.get('result_deleted') for j in group) and
                      any(j['status'] in ('pending','running','stopping') for j in group) for group in slots.values())
        return dict(target=len(slots), valid=valid, pending=pending, unfilled=len(slots)-valid-pending,
                    attempts=len(jobs))

    @staticmethod
    def attempt_counts(jobs):
        """Count launched attempts, independently of route success and queue slots."""
        launched = [job for job in jobs if job.get('started_at') is not None]
        running = [job for job in launched if job['status'] in ('running', 'stopping')]
        ended = [job for job in launched if job['status'] not in ('running', 'stopping')]
        interrupted = [job for job in ended if job['status'] in ('interrupted', 'cancelled')]
        diagnostic = [job for job in ended if job['status'] == 'diagnostic']
        valid = [job for job in ended if job.get('scoring_valid') is True
                 and job['status'] not in ('interrupted', 'cancelled', 'diagnostic')]
        invalid = [job for job in ended if job.get('scoring_valid') is False
                   and job['status'] not in ('interrupted', 'cancelled', 'diagnostic')]
        reasons = {}
        for job in invalid:
            reason = job.get('error') or job.get('reason') or 'unclassified'
            reason = str(reason).strip().splitlines()[-1]
            reasons[reason] = reasons.get(reason, 0) + 1
        return dict(started=len(launched), finished=len(ended), valid=len(valid), invalid=len(invalid),
                    interrupted=len(interrupted), diagnostic=len(diagnostic), running=len(running),
                    unclassified=len(ended)-len(valid)-len(invalid)-len(interrupted)-len(diagnostic),
                    invalid_reasons=reasons)

    def loop(self):
        while not self.closing.wait(.5):
            try:self.step()
            except Exception as exc:
                with self.mutex:self.record_scheduler_error(exc)

    def close(self):
        self.closing.set()
        with self.mutex:
            self.state['paused']=True
            ids=list(self.active)
        if ids:self.action('stop',ids)
        deadline=time.monotonic()+75
        while self.active and time.monotonic()<deadline:
            self.step();time.sleep(.25)
        self.lock_handle.close()
