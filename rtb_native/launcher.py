"""Additive launch path for the independent RTB evaluator; existing runner untouched."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from rtb_native.configuration import ROOT,BENCH,ZOO,environment,model_spec,scene_files,system_config
from rtb_resources import ResourceLease,prepare_resources,discover_gpus,resolve_gpu,check_gpu,check_disk,port_group
from rtb_native.telemetry import atomic_json
from rtb_native.health import write_probe, responsive, HealthWindow
from rtb_native.progress import TerminalProgress, resolve_render_mode
from rtb_native.initialization import road_speed_limit, INITIAL_VELOCITY_CONFIRMATION_POLICY
from rtb_native.navigation import validate_existing_world, ScenePreparationRequired
from rtb_native.background import BACKGROUND_HOST_POLICY, AUTHORED_TERMINAL_POLICY


def save(path,value):
    Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')


def collect_result_status(out,record):
    """Keep initialization errors visible even when scoring never started."""
    summary_path=out/'leaderboard_run_summary.json'
    if summary_path.is_file():
        try:
            summary=json.loads(summary_path.read_text())
            if summary.get('error'):record.setdefault('error',summary['error'])
        except (OSError,ValueError) as exc:
            record.setdefault('error','Could not read evaluator summary: '+str(exc))
    if not (out/'leaderboard_metrics.json').exists():
        record.setdefault('error','Native evaluator did not produce canonical metrics')
        record['returncode']=record['returncode'] or 1


def write_empty_result_bundle(out,scene,metadata_path,summary):
    """Keep the canonical file contract even when UE fails before any frame."""
    if (out/'leaderboard_metrics.json').is_file():return
    if str(BENCH) not in sys.path:sys.path.insert(0,str(BENCH))
    from leaderboard.metrics.evaluator import evaluate_leaderboard
    from leaderboard.core.metrics_csv import save_metrics_csv
    config=json.loads(Path(metadata_path).read_text())
    config.update(scenario_id=scene,route_id=scene,ego_mode=summary.get('ego_mode','agent_ego'),runtime_summary=summary,
        runtime_framework='RoadTailBench native',render_mode=summary.get('render_mode','offscreen'))
    metrics=evaluate_leaderboard([],config)
    metrics.update(scoring_valid=False,observed_frame_count=0)
    frames=out/'leaderboard_frame_log.jsonl'
    if not frames.exists():frames.touch(exist_ok=False)
    atomic_json(out/'leaderboard_scenario_config.json',config)
    atomic_json(out/'leaderboard_metrics.json',metrics)
    save_metrics_csv(out/'leaderboard_metrics.csv',metrics)


def record_interruption(out, record):
    """Retain the last observed evidence, mark manual exit invalid for scoring."""
    path=out/'leaderboard_run_summary.json'
    try:summary=json.loads(path.read_text())
    except (OSError,ValueError):summary={}
    summary.update(scene_id=record['scene'],status='interrupted',termination_reason='user_interrupt',
        error='Manually stopped',scoring_valid=False,output_dir=str(out))
    atomic_json(path,summary)
    metrics_path=out/'leaderboard_metrics.json'
    if metrics_path.is_file():
        metrics=json.loads(metrics_path.read_text())
        metrics['scoring_valid']=False
        metrics['termination_reason']='user_interrupt'
        for name in ('scenario_pass','behavior_scenario_pass','hazard_scenario_pass'):
            if name in metrics.get('metrics',{}):
                metric=metrics['metrics'][name];metric['score']=0.
                metric['details'].update(valid=False,passed=False,invalid_reasons=['user_interrupt'])
                if 'per_label_outcomes' in metric['details']:
                    metric['details']['per_label_outcomes']={label:None for label in metric['details']['per_label_outcomes']}
        atomic_json(metrics_path,metrics)
        # Stable exporter; only updates this attempt after the explicit stop.
        if str(BENCH) not in sys.path:sys.path.insert(0,str(BENCH))
        from leaderboard.core.metrics_csv import save_metrics_csv
        save_metrics_csv(out/'leaderboard_metrics.csv',metrics)
    config_path=out/'leaderboard_scenario_config.json'
    if config_path.is_file():
        config=json.loads(config_path.read_text());config['runtime_summary']=summary
        atomic_json(config_path,config)
    record.update(returncode=130,interrupted=True,error='Manually stopped')
    live_path=out/'live_state.json'
    try:live=json.loads(live_path.read_text())
    except (OSError,ValueError):live={}
    atomic_json(live_path,dict(live,updated_at=time.time(),phase='finished',final_status='interrupted',termination_reason='user_interrupt'))


def run_one(args,scene):
    follow_ego=getattr(args,'follow_ego',True)
    files=scene_files(scene)
    expert=args.model=='expert_replay'
    stabilization_ticks=getattr(args,'ego_stabilization_ticks',5)
    save_images=getattr(args,'save_input_images',False)
    from rtb_native.run_limits import limit_policy
    from rtb_native.goal import goal_config
    completion=goal_config(getattr(args,'goal_tolerance_m',10.))
    from rtb_native.contracts import episode_time_policy, EXPERT_ACTOR_PRESENCE_POLICY, EXPERT_CLEANUP_POLICY
    run_limits=limit_policy(getattr(args,'max_speed_kmh',150.),getattr(args,'max_reference_distance_m',20.),expert)
    initial_speed=None if expert else road_speed_limit(json.loads(files['metadata'].read_text()))
    render_mode=resolve_render_mode(args.model,getattr(args,'render_mode','auto'),getattr(args,'existing_carla',False),getattr(args,'windowed',False))
    if expert:
        files['expert_source']=BENCH/'scenarios'/(scene.rstrip('E')+'.py')
        if not files['expert_source'].is_file():raise FileNotFoundError(files['expert_source'])
    output_root=Path(getattr(args,'output_root',None) or BENCH/'outputs').resolve()
    out=output_root/args.model/(scene+'_native_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8])
    spec=model_spec(args.model,out)
    python,env=environment(args.model,spec,args.gpu)
    if args.dry_run:
        print(json.dumps(dict(framework='RoadTailBench native',model=args.model,scene=scene,output=str(out),python=python,
            gpu=args.gpu,port=args.port,files={k:str(v) for k,v in files.items()},
            legacy_framework_in_search_path=False,existing_carla=getattr(args,'existing_carla',False),follow_ego=follow_ego,
            render_mode=render_mode,initial_speed_kmh=initial_speed,ego_stabilization_ticks=stabilization_ticks,
            save_input_images=save_images,algorithm_run_limits=run_limits,**completion,
            preparation_policy=None if expert else 'rolling_before_background.v2',
            background_host_policy=None if expert else BACKGROUND_HOST_POLICY,
            authored_terminal_policy=None if expert else AUTHORED_TERMINAL_POLICY,
            expert_actor_presence_policy=EXPERT_ACTOR_PRESENCE_POLICY if expert else None,
            expert_cleanup_policy=EXPERT_CLEANUP_POLICY if expert else None,
            initial_velocity_confirmation_policy=None if expert else INITIAL_VELOCITY_CONFIRMATION_POLICY,
            navigation_policy=None if expert else 'map_geometry_unrestricted.v1',
            episode_time_policy=episode_time_policy(),lifecycle_policy='prepared_target_world.v1'),ensure_ascii=False,indent=2))
        return 0
    existing=getattr(args,'existing_carla',False)
    output_root.mkdir(parents=True,exist_ok=True)
    if existing:
        resources=resolve_gpu(args.gpu,discover_gpus())
        check_gpu(resources,args.min_free_memory_mib,args.max_used_memory_mib)
        resources.update(port=args.port,ports=list(port_group(args.port)),
            disk_free_gib=round(check_disk(output_root,args.min_disk_free_gib),2),existing_carla=True)
    else:
        resources=prepare_resources(args.gpu,args.port,system_config(),output_root,args.min_free_memory_mib,
                                    args.max_used_memory_mib,args.min_disk_free_gib,reuse_tcp=True)
    python,env=environment(args.model,spec,resources['uuid'])
    with ResourceLease(resources['uuid'],args.port):
        out.mkdir(parents=True,exist_ok=False)
        print('RESULT_DIRECTORY='+str(out),flush=True)
        print('RUN_RESOURCES='+json.dumps(resources),flush=True)
        atomic_json(out/'live_state.json',dict(updated_at=time.time(),phase='starting',observer_error=None))
        if spec.get('constructor') != 'rtb':
            (out/'Bench2DriveZoo').symlink_to(os.path.relpath(ZOO/'models/Bench2DriveZoo',out),target_is_directory=True)
        save(out/'agent_spec.json',spec)
        env.update(HQJ_AGENT_SPEC=str(out/'agent_spec.json'),HQJ_RUN_DIR=str(out),RTB_OUTPUT_DIR=str(out),
            PYTHONUNBUFFERED='1',
            RTB_ADS_OUTPUT_DIR=str(out/'native'),SAVE_PATH=str(out/'native'),RTB_SCENE_ID=scene,RTB_METADATA_PATH=str(files['metadata']),
            CARLA_HOST='localhost',CARLA_PORT=str(args.port),CARLA_ROOT=system_config()['carla_root'],
            RTB_TM_PORT=str(args.port+4),ROADTAILBENCH_TM_PORT=str(args.port+4),HQJ_TRANSITION_CONTRACT='1',
            HQJ_CPU_THREADS=str(args.cpu_threads),RTB_ADS_CUDA_VISIBLE_DEVICES=resources['uuid'],
            HQJ_EGO_BLUEPRINT={'lmdrive':'vehicle.lincoln.mkz_2017','original_uniad':'vehicle.nissan.micra'}.get(args.model,'vehicle.lincoln.mkz_2020'))
        if spec.get('constructor') == 'rtb':
            env['HQJ_EGO_BLUEPRINT']=spec.get('ego_blueprint','vehicle.lincoln.mkz_2020')
        for key in ('HQJ_RECORD_VIDEO','HQJ_DIAGNOSTIC_TICKS','HQJ_CONTROL_TRACE'):
            env.pop(key,None)
        env['RTB_EXISTING_CARLA']='1' if existing else '0'
        env['RTB_RENDER_MODE']=render_mode
        env['RTB_EGO_STABILIZATION_TICKS']=str(stabilization_ticks)
        env['RTB_MAX_SPEED_KMH']=str(run_limits['max_speed_kmh'])
        env['RTB_MAX_REFERENCE_DISTANCE_M']=str(run_limits['max_reference_distance_m'])
        env['RTB_GOAL_TOLERANCE_M']=str(completion['route_goal_tolerance_m'])
        env['RTB_SAVE_INPUT_IMAGES']='1' if save_images else '0'
        env.pop('SAVE_PATH',None)
        env['DEBUG_CHALLENGE']='0'
        env['RTB_FOLLOW_EGO']='1' if follow_ego else '0'
        if args.diagnostic_ticks:env['HQJ_DIAGNOSTIC_TICKS']=str(args.diagnostic_ticks)
        runtime=out/'runtime';runtime.mkdir()
        # Several model adapters use ROUTES only as an output-label stem.
        # Supply RTB's new scene identity rather than an old framework XML.
        route_label=runtime/('route_'+scene.lower()+'.json')
        save(route_label,dict(scene_id=scene,definition=str(ROOT/'config/native_scenes.json')))
        env['ROUTES']=str(route_label)
        if args.model=='lmdrive':
            # bitsandbytes 0.37 searches only the unversioned libcudart name;
            # the pip CUDA 11.7 runtime provides libcudart.so.11.0.
            site=Path(env['CONDA_PREFIX'])/'lib/python3.9/site-packages'
            cudart=site/'nvidia/cuda_runtime/lib/libcudart.so.11.0'
            if not cudart.is_file():raise FileNotFoundError(cudart)
            libraries=runtime/'cuda_libs';libraries.mkdir()
            (libraries/'libcudart.so').symlink_to(cudart)
            env['LD_LIBRARY_PATH']=str(libraries)+':'+env['LD_LIBRARY_PATH']
        # Reuse machine-specific engine configuration data, not evaluation source.
        for name in ('Engine.ini','DefaultEngine.ini'):
            text=(ROOT/'config/carla'/name).read_text().replace('${RUN_DDC}',str(runtime/'DDC'))
            (runtime/name).write_text(text)
        from rtb_native.simulator import Simulator
        simulator=None if existing else Simulator(runtime,resources['graphics_adapter'],args.port)
        if simulator is not None:
            simulator.render_mode=render_mode
            simulator.system=dict(simulator.system,boot_map=json.loads(files['metadata'].read_text())['town'])
        progress=TerminalProgress(out,scene)
        command=[python,'-S','-B',str(ROOT/'rtb_native/bootstrap.py'),'expert_worker' if expert else 'worker']
        record=dict(framework='RoadTailBench native',model=args.model,scene=scene,output=str(out),resources=resources,
            command=command,started_at=time.time(),diagnostic_ticks=args.diagnostic_ticks,returncode=1,existing_carla=existing,
            follow_ego=follow_ego,render_mode=render_mode,initial_speed_kmh=initial_speed,
            ego_stabilization_ticks=stabilization_ticks,save_input_images=save_images,algorithm_run_limits=run_limits,**completion,
            lifecycle_policy='prepared_target_world.v1')
        info=process=None
        try:
            if (out/'stop_request.json').exists():raise KeyboardInterrupt()
            if existing:
                probe=runtime/'existing_probe.py'
                probe.write_text("import carla,json; c=carla.Client('127.0.0.1',%d); c.set_timeout(30); w=c.get_world(); print(json.dumps({'server_version':c.get_server_version(),'map':w.get_map().name,'available_maps':c.get_available_maps(),'dynamic_actors':[a.id for a in w.get_actors() if a.type_id.startswith(('vehicle.','walker.','sensor.','controller.ai.walker'))]}))\n"%args.port)
                probe_boot=runtime/'existing_probe_boot.py'
                probe_boot.write_text("import sys,os,json,runpy; paths=json.loads(os.environ['RTB_PYTHON_PATHS']); packages=[p for p in paths if 'site-packages' in p]; sys.path[:]=[p for p in paths if p not in packages]+sys.path+packages; runpy.run_path(%r)\n"%str(probe))
                try:result=subprocess.run([python,'-S','-B',str(probe_boot)],env=env,capture_output=True,text=True,timeout=45)
                except subprocess.TimeoutExpired as exc:raise ScenePreparationRequired('Existing CARLA probe timed out; restore the server before resuming') from exc
                if result.returncode:raise ScenePreparationRequired('Existing CARLA is not ready: '+result.stderr[-1500:])
                existing_info=json.loads(result.stdout.splitlines()[-1])
                if not any(name.split('/')[-1]==scene for name in existing_info['available_maps']):raise RuntimeError('Existing CARLA does not provide scene '+scene)
                save(runtime/'existing_carla.json',existing_info)
                validate_existing_world(existing_info,json.loads(files['metadata'].read_text())['town'])
            if (out/'stop_request.json').exists():raise KeyboardInterrupt()
            if simulator is not None:
                info=simulator.start();record['ue']=info
                simulator.ready(python,env,stop_requested=lambda:(out/'stop_request.json').exists(),progress=progress.update)
            save(out/'process.json',record)
            with (out/'evaluator.log').open('x') as log:
                process=subprocess.Popen(command,cwd=out,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                record['model_pid']=process.pid;save(out/'process.json',record)
                try:record['model_start_ticks']=Path('/proc',str(process.pid),'stat').read_text().rsplit(')',1)[1].split()[19]
                except (OSError,IndexError):pass
                save(out/'process.json',record)
                deadline=time.monotonic()+args.wall_timeout
                health_probe=write_probe(runtime,args.port)
                health=HealthWindow();next_health=time.monotonic()+5.
                worker_started=time.monotonic()
                while process.poll() is None:
                    # Separate launcher liveness from the last observed Ego
                    # sample; never make stale vehicle observations look fresh.
                    simulator_lines=simulator.log_tail().splitlines() if simulator is not None and hasattr(simulator,'log_tail') else []
                    atomic_json(out/'launcher_state.json',dict(updated_at=time.time(),worker_alive=True,
                        render_mode=render_mode,simulator_detail=simulator_lines[-1][-350:] if simulator_lines else None))
                    progress.update()
                    if (out/'stop_request.json').exists():raise KeyboardInterrupt()
                    if simulator is not None and simulator.process.poll() is not None:
                        record.update(returncode=1,simulator_unavailable=True,
                            error='Owned CARLA process exited during episode; inspect runtime/carla logs')
                        break
                    if simulator is not None and hasattr(simulator,'failure_detail') and simulator.failure_detail():
                        record.update(returncode=1,simulator_unavailable=True,
                            error='CARLA native crash: '+simulator.failure_detail())
                        break
                    if time.monotonic()>=deadline:
                        record.update(returncode=124,error='wall timeout');break
                    if time.monotonic()>=next_health:
                        try:live=json.loads((out/'live_state.json').read_text())
                        except (OSError,ValueError):live={}
                        # load_world can legitimately serialize RPC while loading
                        # assets. Do not classify its initial bounded grace as a crash.
                        loading=live.get('phase') in ('connecting','loading_map') and time.monotonic()-worker_started<180.
                        if not loading and health.update(responsive(python,env,health_probe)):
                            record.update(returncode=1,simulator_unavailable=True,
                                error='CARLA RPC failed three health checks; server crashed or became unresponsive')
                            break
                        next_health=time.monotonic()+5.
                    time.sleep(.25)
                else:
                    record['returncode']=process.returncode
                    if existing and process.returncode not in (0,130) and not responsive(python,env,health_probe):
                        record.update(simulator_unavailable=True,error='Evaluator exited and existing CARLA RPC is unavailable')
        except KeyboardInterrupt:record.update(returncode=130,error='interrupted',interrupted=True)
        except ScenePreparationRequired as exc:record.update(returncode=1,error=str(exc),existing_server_action_required=True)
        except Exception as exc:record.update(returncode=1,error=str(exc))
        finally:
            try:
                if process is not None:
                    # Let the worker persist interrupted state and clean its
                    # background/sensors before resorting to a group kill.
                    try:
                        if process.poll() is None:os.kill(process.pid,signal.SIGINT)
                    except ProcessLookupError:pass
                    try:process.wait(timeout=60)
                    except subprocess.TimeoutExpired:
                        try:os.killpg(process.pid,signal.SIGKILL)
                        except ProcessLookupError:pass
                        process.wait()
                    # The worker can exit while its scenario subprocess remains.
                    # Drain the private group before stopping the simulator.
                    from rtb_native.simulator import close_owned_process_group
                    close_owned_process_group(process,dict(pid=process.pid,start_ticks=record.get('model_start_ticks')))
            except Exception as exc:
                record.update(cleanup_error=str(exc),returncode=1)
            finally:
                try:
                    if simulator is not None:simulator.close()
                except Exception as exc:record.update(cleanup_error=str(exc),returncode=1)
                if record.get('cleanup_error'):record.setdefault('error','Attempt cleanup failed: '+record['cleanup_error'])
                record['finished_at']=time.time()
                if record.get('interrupted'):record_interruption(out,record)
                collect_result_status(out,record)
                if record.get('simulator_unavailable'):
                    summary_path=out/'leaderboard_run_summary.json'
                    try:failed_summary=json.loads(summary_path.read_text())
                    except (OSError,ValueError):failed_summary={}
                    failed_summary.update(scene_id=scene,status='carla_unavailable',termination_reason='carla_unavailable',
                        error=record['error'],scoring_valid=False,output_dir=str(out),ego_mode='scene_ego' if expert else 'agent_ego')
                    atomic_json(summary_path,failed_summary)
                    config_path=out/'leaderboard_scenario_config.json'
                    if config_path.is_file():
                        failed_config=json.loads(config_path.read_text())
                        failed_config['runtime_summary']=failed_summary
                        atomic_json(config_path,failed_config)
                    if (out/'leaderboard_metrics.json').is_file():
                        metrics=json.loads((out/'leaderboard_metrics.json').read_text())
                        metrics['scoring_valid']=False
                        for key in ('scenario_pass','behavior_scenario_pass','hazard_scenario_pass'):
                            if key in metrics.get('metrics',{}):
                                metrics['metrics'][key]['score']=0.
                                metrics['metrics'][key]['details'].update(valid=False,passed=False,
                                    invalid_reasons=['carla_unavailable'])
                                if 'per_label_outcomes' in metrics['metrics'][key]['details']:
                                    details=metrics['metrics'][key]['details']
                                    details['per_label_outcomes']={name:None for name in details['per_label_outcomes']}
                        atomic_json(out/'leaderboard_metrics.json',metrics)
                        if str(BENCH) not in sys.path:sys.path.insert(0,str(BENCH))
                        from leaderboard.core.metrics_csv import save_metrics_csv
                        save_metrics_csv(out/'leaderboard_metrics.csv',metrics)
                if not (out/'leaderboard_run_summary.json').exists():
                    atomic_json(out/'leaderboard_run_summary.json',dict(scene_id=scene,status='failed',
                        termination_reason='startup_failed',ticks=0,error=record.get('error'),scoring_valid=False,output_dir=str(out),ego_mode='scene_ego' if expert else 'agent_ego'))
                live_path=out/'live_state.json'
                try:live=json.loads(live_path.read_text())
                except (OSError,ValueError):live={}
                summary=json.loads((out/'leaderboard_run_summary.json').read_text())
                summary['render_mode']=render_mode
                atomic_json(out/'leaderboard_run_summary.json',summary)
                config_path=out/'leaderboard_scenario_config.json'
                if config_path.is_file():
                    config=json.loads(config_path.read_text())
                    config['render_mode']=render_mode
                    config['runtime_summary']=summary
                    atomic_json(config_path,config)
                if not (out/'leaderboard_metrics.json').exists():
                    try:write_empty_result_bundle(out,scene,files['metadata'],summary)
                    except Exception as exc:record['result_bundle_error']=str(exc)
                atomic_json(live_path,dict(live,updated_at=time.time(),phase='finished',
                    final_status=summary.get('status'),termination_reason=summary.get('termination_reason'),
                    observer_error=record.get('error')))
                atomic_json(out/'launcher_state.json',dict(updated_at=time.time(),worker_alive=False,render_mode=render_mode,final_status=summary.get('status')))
                save(out/'exit.json',record)
                if getattr(args,'result_report',None):save(args.result_report,record)
        print(json.dumps(record,ensure_ascii=False),flush=True)
        return record['returncode']
