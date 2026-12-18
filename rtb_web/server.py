"""Loopback-only HTTP UI and API for local test orchestration."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
from pathlib import Path
import secrets
import subprocess
import shutil
import signal
import threading
import time
from urllib.parse import unquote, urlparse, parse_qs
import uuid
import traceback

from rtb_native.configuration import ROOT, BENCH, EVALUATORS as LABELS
from rtb_native.telemetry import atomic_json
from .queue import QueueManager, scene_catalog, DISPLAY_NAMES
from .results import build_report, find_runs, read_json

STATIC = Path(__file__).parent / 'static'


def generate_report(folders,target,model,scene):
    """Keep matplotlib/Pillow and their native descriptors out of HTTP threads."""
    import sys
    payload=json.dumps(dict(folders=folders,target=str(target),model=model,scene=scene))
    result=subprocess.run([sys.executable,'-B',str(ROOT/'tools/rtb_report.py')],input=payload,
        capture_output=True,text=True,cwd=ROOT,timeout=180)
    if result.returncode:raise RuntimeError('Report generation failed: '+result.stderr[-2500:])
    return read_json(Path(target)/'summary.json')


class Console:
    def __init__(self, manager):
        self.manager = manager
        self.token = secrets.token_urlsafe(32)
        self.reports = read_json(manager.directory / 'reports.json', {})
        for report in self.reports.values():
            if report['status'] == 'running':report.update(status='failed', error='服务重启，请重新生成')
        self.report_lock = threading.Lock()
        self.plot_lock = threading.Lock()
        self.gpu_cache = (0, [], None)

    def catalog(self):
        now = time.time()
        if now-self.gpu_cache[0] > 5:
            devices, error = self.manager.devices();self.gpu_cache = (now, devices, error)
        return dict(token=self.token, models=[dict(id=k,name=DISPLAY_NAMES.get(k,v)) for k,v in LABELS.items()],
            scenes=scene_catalog(), gpus=self.gpu_cache[1], gpu_error=self.gpu_cache[2])

    def state(self):
        result=self.manager.snapshot()
        result['runs']=find_runs(self.manager.outputs, LABELS)
        with self.report_lock:result['reports']=list(self.reports.values())
        return result

    def delete_run(self, payload):
        """Recoverable removal confined to one model; never follow run symlinks."""
        model, run_id=payload.get('model'),payload.get('run_id')
        if model not in LABELS or not isinstance(run_id,str) or Path(run_id).name!=run_id:
            raise ValueError('Invalid model or run ID')
        base=(self.manager.outputs/model).resolve()
        source=base/run_id
        if source.is_symlink() or source.resolve().parent!=base or not source.is_dir():
            raise ValueError('Run directory is missing or unsafe')
        with self.manager.mutex, self.report_lock:
            record=next((r for r in find_runs(self.manager.outputs,[model]) if r['id']==run_id),None)
            if record is None or record['status']=='running':raise ValueError('Stop the run before deleting its results')
            if any(job.get('output')==str(source) for job,_,_ in self.manager.active.values()):
                raise ValueError('Task is still cleaning up')
            process=read_json(source/'process.json')
            from rtb_native.simulator import alive
            # PIDs are reused, and crashed children may remain zombies. Check
            # recorded start time + non-zombie identity, never PID existence alone.
            identities=[dict(pid=process.get('model_pid'),start_ticks=process.get('model_start_ticks')),
                        process.get('ue',{})]
            for identity in identities:
                if identity.get('pid') and identity.get('start_ticks') and alive(identity):
                    raise ValueError('A run process is still alive; wait for cleanup')
            # Old attempts did not store worker start ticks. Inspect argv only
            # for a native worker whose current environment names this exact run.
            pid=process.get('model_pid')
            if pid and not process.get('model_start_ticks'):
                try:
                    process_dir=Path('/proc',str(pid))
                    running=process_dir.joinpath('stat').read_text().rsplit(')',1)[1].split()[0]!='Z'
                    environ=process_dir.joinpath('environ').read_bytes().split(b'\0')
                    if running and ('HQJ_RUN_DIR='+str(source)).encode() in environ:
                        raise ValueError('A run worker is still alive; wait for cleanup')
                except (OSError,IndexError):pass
            if any(report['status']=='running' and str(source) in report.get('source_runs',[]) for report in self.reports.values()):
                raise ValueError('Report is still reading this run')
            trash=base/'_trash';trash.mkdir(exist_ok=True)
            key=uuid.uuid4().hex[:16];target=trash/key
            source.rename(target)
            atomic_json(trash/(key+'.json'),dict(run_id=run_id,model=model,deleted_at=time.time()))
            for job in self.manager.state['jobs']:
                if job.get('output')==str(source):job['result_deleted']=True
            self.manager.save()
            for report in self.reports.values():
                inputs=report.get('source_runs') or [r.get('path') for r in read_json(Path(report['path'])/'summary.json').get('selected_runs',[])]
                if str(source) in inputs:report.update(status='stale',error='Source run deleted; regenerate using current selection')
            atomic_json(self.manager.directory/'reports.json',self.reports)
        return dict(deleted=True,trash_id=key)

    def trash(self):
        return [dict(read_json(path),trash_id=path.stem) for model in LABELS
                for path in (self.manager.outputs/model/'_trash').glob('*.json')]

    def restore_run(self,payload):
        model,key=payload.get('model'),payload.get('trash_id')
        if model not in LABELS or not isinstance(key,str) or len(key)!=16 or any(c not in '0123456789abcdef' for c in key):
            raise ValueError('Invalid recycle-bin item')
        base=(self.manager.outputs/model).resolve();trash=base/'_trash';source=trash/key
        info=read_json(trash/(key+'.json'));name=info.get('run_id','')
        if not name or Path(name).name!=name or (base/name).exists() or source.is_symlink() or not source.is_dir():
            raise ValueError('Cannot restore this run')
        with self.manager.mutex:
            source.rename(base/name);(trash/(key+'.json')).unlink()
            for job in self.manager.state['jobs']:
                if job.get('output')==str(base/name):job['result_deleted']=False
            self.manager.save()
        return dict(restored=True)

    def report(self, payload):
        model, scene = payload.get('model'), payload.get('scene') or None
        if model not in LABELS or (scene and scene not in {s['id'] for s in scene_catalog()}):
            raise ValueError('无效模型或场景')
        ids=payload.get('run_ids', [])
        if not ids or len(set(ids))!=len(ids):raise ValueError('请明确选择至少一次运行')
        allowed={r['id']:r for r in find_runs(self.manager.outputs, [model]) if not scene or r['scene']==scene}
        if not set(ids).issubset(allowed):raise ValueError('运行目录不属于所选模型／场景')
        if any(allowed[key]['status']=='running' for key in ids):raise ValueError('运行尚未结束，请等待或终止后再生成')
        key=uuid.uuid4().hex[:16]
        target=self.manager.outputs / model / '_analysis' / (scene or 'selected_scenes') / key
        report=dict(id=key, model=model, scene=scene or 'all',scenes=sorted({allowed[run]['scene'] for run in ids}),status='running', created_at=time.time(), path=str(target),
                    source_runs=[allowed[run]['path'] for run in ids])
        with self.report_lock:
            self.reports[key]=report;atomic_json(self.manager.directory/'reports.json', self.reports)
        def work():
            try:
                with self.plot_lock:
                    result=generate_report([allowed[run]['path'] for run in ids],target,model,scene)
                patch=dict(status='completed',valid_runs=result['valid_runs'],excluded_count=len(result['excluded_runs']))
            except Exception as exc:
                (self.manager.directory/('report_'+key+'.log')).write_text(traceback.format_exc())
                patch=dict(status='failed',error=str(exc))
            with self.report_lock:
                report.update(patch);atomic_json(self.manager.directory/'reports.json',self.reports)
        threading.Thread(target=work,daemon=True).start()
        return dict(id=key)

    def stop_run(self, payload):
        model, run_id=payload.get('model'),payload.get('run_id')
        if model not in LABELS:raise ValueError('无效模型')
        allowed={r['id']:r for r in find_runs(self.manager.outputs,[model])}
        run=allowed.get(run_id)
        if not run or run['status']!='running':raise ValueError('运行不存在或已经结束')
        atomic_json(Path(run['path'])/'stop_request.json',dict(requested_at=time.time(),reason='user_interrupt',source='web'))
        return dict(status='stop_requested')

    def directory_path(self,payload):
        """Return a confined recorded result/report path for clipboard copying."""
        if payload.get('report_id'):
            with self.report_lock:report=dict(self.reports.get(payload['report_id'],{}))
            if report.get('status')!='completed':raise ValueError('报告尚未生成完成')
            candidate=Path(report['path'])
        else:
            model,run_id=payload.get('model'),payload.get('run_id')
            if model not in LABELS or not isinstance(run_id,str) or Path(run_id).name!=run_id:
                raise ValueError('无效运行目录')
            candidate=self.manager.outputs/model/run_id
        base=self.manager.outputs.resolve()
        if candidate.is_symlink() or not candidate.is_dir() or base not in candidate.resolve().parents:
            raise ValueError('保存目录不存在或路径不安全')
        return dict(path=str(candidate.resolve()))



def handler(main_console, debug_console=None):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):pass

        def send(self, data, code=200, content_type='application/json; charset=utf-8'):
            if not isinstance(data, bytes):
                data=json.dumps(data,ensure_ascii=False,allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type',content_type)
            self.send_header('Content-Length',str(len(data)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data:; object-src 'none'; frame-ancestors 'none'")
            self.end_headers();self.wfile.write(data)

        def local_request(self):
            return self.headers.get('Host') in ('127.0.0.1:'+str(self.server.server_port), 'localhost:'+str(self.server.server_port))

        def do_GET(self):
            if not self.local_request():self.send(dict(error='Local host required'),403);return
            console=debug_console if parse_qs(urlparse(self.path).query).get('scope')==['debug'] else main_console
            if console is None:self.send(dict(error='Debug queue unavailable'),400);return
            path=unquote(urlparse(self.path).path)
            try:
                if path=='/api/config':self.send(console.catalog());return
                if path=='/api/state':self.send(console.state());return
                if path=='/api/trash':self.send(console.trash());return
                if path.startswith('/api/report/'):
                    key=path.split('/')[-1]
                    with console.report_lock:report=dict(console.reports.get(key,{}))
                    if not report:raise ValueError('报告不存在')
                    if report['status']=='completed':report['summary']=read_json(Path(report['path'])/'summary.json')
                    self.send(report);return
                if path.startswith('/artifact/'):
                    parts=path.split('/')
                    if len(parts)!=4:raise ValueError('无效文件')
                    key,name=parts[2:]
                    with console.report_lock:report=console.reports.get(key)
                    if not report or report['status']!='completed':raise ValueError('报告未生成')
                    if Path(name).name != name or Path(name).suffix not in ('.csv','.json','.png','.svg','.pdf','.tiff'):
                        raise ValueError('文件类型不支持')
                    candidate=Path(report['path'])/name
                    if not candidate.is_file() or candidate.is_symlink():raise ValueError('文件不存在')
                    self.send(candidate.read_bytes(),content_type=mimetypes.guess_type(name)[0] or 'application/octet-stream');return
                files={'/':'index.html','/app.js':'app.js','/i18n.js':'i18n.js','/style.css':'style.css'}
                if path not in files:self.send(dict(error='Not found'),404);return
                file=STATIC/files[path]
                self.send(file.read_bytes(),content_type=mimetypes.guess_type(str(file))[0]+'; charset=utf-8')
            except (ValueError, OSError) as exc:self.send(dict(error=str(exc)),400)

        def do_POST(self):
            console=debug_console if parse_qs(urlparse(self.path).query).get('scope')==['debug'] else main_console
            if console is None:self.send(dict(error='Debug queue unavailable'),400);return
            if not self.local_request() or not secrets.compare_digest(self.headers.get('X-RTB-Token',''),console.token):
                self.send(dict(error='Invalid local request token'),403);return
            origin=self.headers.get('Origin')
            if origin and origin not in ('http://127.0.0.1:'+str(self.server.server_port),'http://localhost:'+str(self.server.server_port)):
                self.send(dict(error='Cross-origin request rejected'),403);return
            try:
                size=int(self.headers.get('Content-Length',0))
                if not 0 < size <= 1024*1024:raise ValueError('Invalid request size')
                data=json.loads(self.rfile.read(size))
                path=urlparse(self.path).path
                if path=='/api/jobs':result=console.manager.create(data)
                elif path=='/api/queue':console.manager.action(data.get('action'),data.get('ids'));result=dict(ok=True)
                elif path=='/api/report':result=console.report(data)
                elif path=='/api/stop-run':result=console.stop_run(data)
                elif path=='/api/delete-run':result=console.delete_run(data)
                elif path=='/api/restore-run':result=console.restore_run(data)
                elif path=='/api/directory-path':result=console.directory_path(data)
                else:self.send(dict(error='Not found'),404);return
                self.send(result)
            except (ValueError, KeyError, TypeError, OSError) as exc:self.send(dict(error=str(exc)),400)
    return Handler


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=8765)
    parser.add_argument('--state-dir',type=Path,default=ROOT/'.rtb_web')
    args=parser.parse_args()
    manager=QueueManager(args.state_dir)
    console=Console(manager)
    debug=QueueManager(args.state_dir/'debug',outputs=BENCH/'debug_outputs')
    debug_console=Console(debug)
    debug_console.token=console.token
    manager.peers=[debug];debug.peers=[manager]
    server=ThreadingHTTPServer(('127.0.0.1',args.port),handler(console,debug_console))
    server.daemon_threads=True
    def dispatch():
        while not manager.closing.wait(.5):
            for queue in (manager,debug):
                try:queue.step()
                except Exception as exc:
                    with queue.mutex:
                        queue.record_scheduler_error(exc)
    thread=threading.Thread(target=dispatch,daemon=True);thread.start()
    def interrupt(*_):raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupt)
    print('RoadTailBench web console: http://127.0.0.1:%d (queue paused; no inference until Start)'%server.server_port,flush=True)
    try:server.serve_forever(poll_interval=.5)
    except KeyboardInterrupt:pass
    finally:
        server.server_close();manager.close();debug.close()


if __name__=='__main__':main()
