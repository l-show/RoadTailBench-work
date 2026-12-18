"""RTB-owned simulator process lifecycle for an isolated native run."""
import json
import hashlib
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from rtb_native.configuration import ROOT,system_config
from rtb_resources import simulator_environment, check_simulator_project, check_ports
from rtb_native.telemetry import atomic_json


def alive(record):
    try:
        stat=(Path('/proc')/str(record['pid'])/'stat').read_text().rsplit(')',1)[1].split()
        return stat[0]!='Z' and stat[19]==record['start_ticks']
    except (OSError,IndexError):return False


class Simulator:
    def __init__(self,runtime,device,port):
        self.runtime,self.device,self.port=Path(runtime),device,port
        self.process=None
        self.record=None
        self.system=system_config()
        self.render_mode='offscreen'

    def log_tail(self):
        log=self.runtime/'carla/stdout.log'
        if not log.is_file():return ''
        with log.open('rb') as stream:
            stream.seek(max(0,log.stat().st_size-16000))
            return stream.read().decode(errors='replace')

    def failure_detail(self):
        lines=self.log_tail().splitlines()
        matches=[line for line in lines if any(word in line for word in
            ('Fatal error:', 'Signal 11 caught', 'Unhandled Exception:', 'Assertion failed:'))]
        return '\n'.join(dict.fromkeys(matches))[-1800:]

    def start(self):
        check_simulator_project(self.system)
        directory=self.runtime/'carla';directory.mkdir()
        # UE's derived-data cache is designed for concurrent processes. Keep
        # generated assets across attempts instead of rebuilding gigabytes for
        # each scene. Key by project, engine and rendering configuration.
        signature='\n'.join([str(Path(self.system['carla_project']).resolve()),
            str(Path(self.system['ue_editor']).resolve()),self.render_mode,
            (self.runtime/'DefaultEngine.ini').read_text()])
        # Per-attempt DDC paths are incidental, not configuration changes.
        signature=signature.replace(str(self.runtime/'DDC'),'${RUN_DDC}')
        cache=ROOT/'.rtb_cache/derived_data'/hashlib.sha256(signature.encode()).hexdigest()[:16]
        cache.mkdir(parents=True,exist_ok=True)
        for name in ('Engine.ini','DefaultEngine.ini'):
            content=(self.runtime/name).read_text().replace(str(self.runtime/'DDC'),str(cache)).replace('${RUN_DDC}',str(cache))
            if '${CARLA_PROJECT_DIR}' in content:
                content=content.replace('${CARLA_PROJECT_DIR}',str(Path(self.system['carla_project']).resolve().parent))
            if '${ENGINE_DDC}' in content:
                engine_cache=Path(self.system['ue_editor']).resolve().parents[2]/'DerivedDataCache'
                content=content.replace('${ENGINE_DDC}',str(engine_cache))
            # Retain distance fields while constraining build/submission
            # timing around UE4.26's observed render-proxy lifetime failures.
            content+='\n[SystemSettings]\nr.AOAsyncBuildQueue=0\nr.OneFrameThreadLag=0\nr.RHICmdBypass=1\n'
            content+='\n[CrashReportClient]\nbAgreeToCrashUpload=False\nbImplicitSend=False\nDataRouterUrl=\nCrashReportReceiverIP=\n'
            (directory/name).write_text(content)
        privacy=directory/'EditorSettings.ini'
        privacy.write_text('[/Script/UnrealEd.CrashReportsPrivacySettings]\nbSendUnattendedBugReports=False\n'
            '[/Script/UnrealEd.AnalyticsPrivacySettings]\nbSendUsageData=False\n')
        if self.render_mode=='no-rendering':
            # NullRHI avoids constructing a Vulkan renderer entirely. Only
            # expert scripts without camera inputs may select this mode.
            with (directory/'DefaultEngine.ini').open('a') as stream:
                stream.write('\n[/Script/Engine.RendererSettings]\nr.GenerateMeshDistanceFields=False\n')
        identity=str(uuid.uuid4())
        command=[self.system['ue_editor'],self.system['carla_project'],'/Game/Carla/Maps/'+self.system['boot_map'],
            '-game','-RenderOffScreen','-vulkan','-graphicsadapter='+str(self.device),
            '-carla-rpc-port='+str(self.port),'-carla-streaming-port='+str(self.port+1),
            '-nosound','-unattended','-stdout','-FullStdOutLogOutput','-log='+str(directory/'carla.log'),
            '-InstanceId='+identity,'-DEFENGINEINI='+str(directory/'DefaultEngine.ini'),
            '-ENGINEINI='+str(directory/'Engine.ini'),'-EDITORSETTINGSINI='+str(privacy),
            '-nowrite','-DDC=RTBValidationDDC']
        if self.render_mode=='windowed':
            command=[part for part in command if part!='-RenderOffScreen']
            command+=['-windowed','-ResX=1280','-ResY=720']
        if self.render_mode in ('offscreen','windowed'):command.append('-norhithread')
        if self.render_mode=='no-rendering':
            command=[part for part in command if part not in ('-vulkan','-RenderOffScreen') and not part.startswith('-graphicsadapter=')]
            command.append('-nullrhi')
        env=simulator_environment(self.system)
        env['HOME']=str(directory/'home');Path(env['HOME']).mkdir()
        env['XDG_CACHE_HOME']=str(directory/'cache')
        with (directory/'stdout.log').open('x') as log:
            self.process=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,start_new_session=True)
        stat=(Path('/proc')/str(self.process.pid)/'stat').read_text().rsplit(')',1)[1].split()
        self.record=dict(pid=self.process.pid,start_ticks=stat[19],guid=identity,command=command,
            render_mode=self.render_mode,derived_data_cache=str(cache))
        (directory/'process.json').write_text(json.dumps(self.record,indent=2)+'\n')
        return self.record

    def ready(self,python,env,stop_requested=None,progress=None):
        probe=self.runtime/'ready_probe.py'
        probe.write_text("import carla\nc=carla.Client('127.0.0.1',%d)\nc.set_timeout(3)\nassert c.get_world().get_map().name.endswith(%r)\n"%(self.port,self.system['boot_map']))
        # Use the same explicit package search paths as the model worker.
        script=self.runtime/'ready_bootstrap.py'
        script.write_text("import json,os,runpy,sys\np=json.loads(os.environ['RTB_PYTHON_PATHS'])\nsys.path[:]=p+[x for x in sys.path if x and 'site-packages' not in x and 'dist-packages' not in x]\nrunpy.run_path(%r,run_name='__main__')\n"%str(probe))
        deadline=time.monotonic()+600
        started=time.time()
        while time.monotonic()<deadline:
            if stop_requested is not None and stop_requested():raise KeyboardInterrupt()
            fatal=self.failure_detail()
            if self.process.poll() is not None or fatal:
                log=self.runtime/'carla/stdout.log'
                detail=''
                if log.is_file():
                    lines=log.read_text(errors='replace').splitlines()
                    matches=[line for line in lines if any(key in line for key in ('could not be found','Unable to load module','Fatal error:','Error:'))]
                    detail='\n'+'\n'.join(dict.fromkeys(matches[-8:]))[-2500:]
                raise RuntimeError('CARLA failed during startup; inspect runtime/carla logs'+detail+'\n'+fatal)
            log=self.runtime/'carla/stdout.log'
            detail='Waiting for CARLA RPC'
            if log.is_file():
                with log.open('rb') as stream:
                    stream.seek(max(0,log.stat().st_size-12000))
                    lines=stream.read().decode(errors='replace').splitlines()
                detail=next((line[-350:] for line in reversed(lines) if any(word in line for word in
                    ('Building','LoadMap','Bringing World','LogInit:','LogShaderCompilers:'))),detail)
            atomic_json(self.runtime.parent/'live_state.json',dict(updated_at=time.time(),phase='simulator_starting',
                startup_wall_seconds=time.time()-started,startup_detail=detail,render_mode=self.render_mode,observer_error=None))
            if progress is not None:progress()
            try:
                result=subprocess.run([python,'-S','-B',str(script)],env=env,stdout=subprocess.DEVNULL,
                                      stderr=subprocess.DEVNULL,timeout=10)
                if result.returncode==0:return
            except subprocess.TimeoutExpired:pass
            time.sleep(2)
        raise TimeoutError('CARLA startup exceeded 600s for '+self.system['boot_map']+'; last activity: '+detail)

    def close(self):
        if self.process is None:return
        close_owned_process_group(self.process,self.record)
        deadline=time.monotonic()+15.
        while True:
            try:check_ports(self.port,reuse_tcp=True);break
            except RuntimeError as exc:
                if time.monotonic()>=deadline:
                    atomic_json(self.runtime/'carla/shutdown.json',dict(process_group_exited=True,ports_released=False,
                        error=str(exc),finished_at=time.time(),pid=self.record['pid'],start_ticks=self.record['start_ticks']))
                    raise RuntimeError('CARLA port group is still occupied after owned process shutdown: '+str(exc))
                time.sleep(.25)
        atomic_json(self.runtime/'carla/shutdown.json',dict(process_group_exited=True,ports_released=True,
            finished_at=time.time(),pid=self.record['pid'],start_ticks=self.record['start_ticks'],
            port_check='exclusive UDP; TCP reuse-address bind AND listen; closed TIME_WAIT permitted'))


def group_members(pid):
    """Non-zombie members of the private session created by start_new_session."""
    members=[]
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():continue
        try:
            fields=(entry/'stat').read_text().rsplit(')',1)[1].split()
            if fields[0]!='Z' and int(fields[2])==pid and int(fields[3])==pid:members.append(int(entry.name))
        except (OSError,ValueError,IndexError):pass
    return members


def close_owned_process_group(process, record):
    """Reap the owned leader AND descendants, including crash-handler hangs."""
    pid=process.pid
    if process.poll() is None and not alive(record):
        raise RuntimeError('Owned process identity changed; refusing to signal')
    # A surviving session member pins the process-group ID. Never signal a
    # group without a member in our private session, even after leader exit.
    for sig,seconds in ((signal.SIGTERM,10.),(signal.SIGKILL,5.)):
        if group_members(pid):
            try:os.killpg(pid,sig)
            except ProcessLookupError:pass
        deadline=time.monotonic()+seconds
        while group_members(pid) and time.monotonic()<deadline:time.sleep(.1)
        if not group_members(pid):break
    if group_members(pid):raise RuntimeError('Owned process group did not exit: '+str(pid))
    process.wait(timeout=5.)
