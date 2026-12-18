"""RoadTailBench's native CARLA episode loop; no upstream evaluation framework."""
import json
import hashlib
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import traceback
from types import SimpleNamespace

from rtb_native.configuration import ROOT,BENCH
from rtb_native.contracts import EpisodeLimits,StallMonitor,validate_control,episode_time_policy
from rtb_native.model_api import RuntimeContext
from rtb_native.models import create_model,audit_imports
from rtb_native.navigation import make_navigation,route_progress,ego_spawn_transform
from rtb_native.sensors import SensorRig
from rtb_native.telemetry import EgoTelemetry, atomic_json
from rtb_native.lifecycle import teardown_episode
from rtb_native.initialization import rolling_start, motion_sample, INITIAL_VELOCITY_CONFIRMATION_POLICY
from rtb_native.input_images import InputImageWriter
from rtb_native.run_limits import RunLimitMonitor, ObservedLimitFailure, limit_policy
from rtb_native.background import BACKGROUND_HOST_POLICY, AUTHORED_TERMINAL_POLICY
from rtb_native.goal import goal_config, observe_goal


def save(path,value):
    Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')


def apply_control(client,ego,control):
    import carla
    result=client.apply_batch_sync([carla.command.ApplyVehicleControl(ego.id,validate_control(control))],False)
    if len(result)!=1 or result[0].has_error():raise RuntimeError('RTB control command failed: '+str(result))


def update_spectator(world,ego):
    """Place the observer behind the current ego pose, including on slopes."""
    if ego is None or not ego.is_alive:return
    import carla
    transform=ego.get_transform()
    forward=transform.get_forward_vector()
    location=carla.Location(x=transform.location.x-forward.x*6.,
        y=transform.location.y-forward.y*6.,z=transform.location.z+3.-forward.z*6.)
    world.get_spectator().set_transform(carla.Transform(location,
        carla.Rotation(pitch=-15.,yaw=transform.rotation.yaw)))


class BackgroundProcess:
    def __init__(self,client,ego,advance,agent,out,model_step=None):
        a,b=socket.socketpair()
        a.settimeout(180)
        self.connection=a
        self.stream=a.makefile('rwb',buffering=0)
        env=os.environ.copy()
        env.update(HQJ_SYNC_FD=str(b.fileno()),RTB_NATIVE_EGO_ID=str(ego.id))
        self.log_path=out/'background.log'
        self.log=self.log_path.open('x')
        self.process=subprocess.Popen([sys.executable,'-S','-B',str(ROOT/'rtb_native/bootstrap.py'),'background'],
            env=env,pass_fds=(b.fileno(),),stdout=self.log,stderr=subprocess.STDOUT)
        b.close()
        self.setup_ticks=0
        self.setup_motion=[]
        try:
            while True:
                event=self.receive()
                if event['kind']=='ready':
                    self.send(dict(kind='continue'))
                    break
                if event['kind']!='init_tick':raise RuntimeError('Unexpected scenario setup message')
                frame=advance().frame
                if model_step is not None:
                    model_step()
                    self.setup_motion.append(motion_sample(ego,RuntimeContext.world.get_snapshot(),'background_setup'))
                elif hasattr(agent,'lidar_buffer'):
                    agent._hqj_preparing=True
                    try:agent()
                    finally:agent._hqj_preparing=False;agent._hqj_last=None
                self.send(dict(kind='tick',frame=frame))
                self.setup_ticks+=1
            if self.receive()['kind']!='step':raise RuntimeError('Scenario did not enter frame loop')
        except BaseException as exc:
            self.close()
            if isinstance(exc, Exception):
                detail = self.log_path.read_text(errors='replace')[-4000:].strip()
                raise RuntimeError(str(exc)+'; inspect background.log\n'+detail) from exc
            raise

    def send(self,value):
        self.stream.write((json.dumps(value)+'\n').encode())

    def receive(self):
        line=self.stream.readline()
        if not line:
            detail=self.log_path.read_text(errors='replace')[-4000:].strip()
            raise RuntimeError('Scenario process ended unexpectedly; inspect background.log\n'+detail)
        return json.loads(line)

    def step(self,frame):
        self.send(dict(kind='tick',frame=frame))
        event=self.receive()
        if event['kind'] not in ('step','finished'):raise RuntimeError('Scenario frame was not acknowledged')
        return event

    def close(self):
        try:self.send(dict(kind='stop'))
        except (OSError,ValueError):pass
        try:self.process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait()
        self.stream.close();self.connection.close();self.log.close()


def episode():
    import carla
    from leaderboard.runtime.frame_logger import RuntimeFrameLogger
    out=Path(os.environ['HQJ_RUN_DIR'])
    metadata=json.loads(Path(os.environ['RTB_METADATA_PATH']).read_text())
    spec=json.loads(Path(os.environ['HQJ_AGENT_SPEC']).read_text())
    limits=EpisodeLimits()
    def phase(name):atomic_json(out/'live_state.json',dict(updated_at=time.time(),phase=name))
    phase('connecting')
    client=carla.Client('127.0.0.1',int(os.environ['CARLA_PORT']))
    client.set_timeout(180)
    boot_world=client.get_world()
    phase('loading_map')
    from rtb_native.navigation import scene_world
    world=scene_world(client,boot_world,metadata['town'],os.environ.get('RTB_EXISTING_CARLA')!='0')
    settings=world.get_settings()
    settings.synchronous_mode=True;settings.fixed_delta_seconds=limits.fixed_delta_seconds
    settings.no_rendering_mode=False
    world.apply_settings(settings)
    weather=carla.WeatherParameters()
    for key,value in metadata.get('weather_parameters',{}).items():
        if hasattr(weather,key):setattr(weather,key,float(value))
    world.set_weather(weather)
    # Background host owns TM, and creates it only for actual autopilot use.
    tm=None
    ego=agent=rig=background=logger=telemetry=preparation_audit=None
    ticks=0;started=time.time();sim_start=None;reason='exception';status='failed';error=None
    goal_evidence=None
    failure_evidence=None
    guard=None
    guard_armed=False
    config=dict(metadata,scenario_id=metadata['scenario_id'],route_id=metadata['scenario_id'],ego_mode='agent_ego',
        runtime_framework='RoadTailBench native',**goal_config(os.environ.get('RTB_GOAL_TOLERANCE_M','10')),
        episode_time_policy=episode_time_policy(),
        preparation_policy='rolling_before_background.v2',
        background_host_policy=BACKGROUND_HOST_POLICY,
        authored_terminal_policy=AUTHORED_TERMINAL_POLICY,
        background_source_sha256=hashlib.sha256((BENCH/'scene_ego'/(metadata['scenario_id'].rstrip('E')+'_scene_ego.py')).read_bytes()).hexdigest(),
        navigation_policy='map_geometry_unrestricted.v1',
        initial_speed_mode='metadata_road_speed_limit',initial_speed_source='road_speed_limit_kmh',
        initial_velocity_confirmation_policy=INITIAL_VELOCITY_CONFIRMATION_POLICY,
        initial_speed_kmh=metadata['road_speed_limit_kmh'],
        ego_stabilization_ticks=int(os.environ.get('RTB_EGO_STABILIZATION_TICKS','5')),
        render_mode=os.environ.get('RTB_RENDER_MODE','offscreen'),
        algorithm_run_limits=limit_policy(os.environ.get('RTB_MAX_SPEED_KMH','150'),
            os.environ.get('RTB_MAX_REFERENCE_DISTANCE_M','20')))
    synchronization=(out/'synchronization.jsonl').open('x')
    images=InputImageWriter(out,os.environ.get('RTB_SAVE_INPUT_IMAGES')=='1')
    RuntimeContext.image_writer=images
    try:
        guard=RunLimitMonitor(metadata.get('reference_trajectory',[]),config['algorithm_run_limits'])
        phase('navigation')
        world_plan,gps_plan=make_navigation(world,metadata,float(spec.get('route_hop_resolution_m',1.)),
                                             audit_path=out/'navigation_topology.json')
        phase('spawning_ego')
        blueprint=world.get_blueprint_library().find(os.environ['HQJ_EGO_BLUEPRINT'])
        blueprint.set_attribute('role_name','hero')
        spawn=ego_spawn_transform(metadata,world_plan[0][0])
        ego=world.try_spawn_actor(blueprint,spawn)
        if ego is None:raise RuntimeError('Native RTB ego spawn failed')
        telemetry=EgoTelemetry(out,'127.0.0.1',int(os.environ['CARLA_PORT']),ego.id)
        telemetry.start()
        RuntimeContext.client,RuntimeContext.world,RuntimeContext.ego=client,world,ego
        apply_control(client,ego,carla.VehicleControl(brake=1.))
        follow_ego=os.environ.get('RTB_FOLLOW_EGO','1')=='1'
        if follow_ego:update_spectator(world,ego)
        def advance():
            previous=world.get_snapshot().frame
            frame=world.tick(180)
            if frame!=previous+1:raise RuntimeError('RTB frame ownership violated')
            snapshot=world.get_snapshot();RuntimeContext.update(snapshot)
            if guard_armed and ego.is_alive:
                p,v=ego.get_location(),ego.get_velocity()
                guard.check((p.x,p.y,p.z),(v.x,v.y,v.z),snapshot.frame,snapshot.timestamp.elapsed_seconds)
            if preparation_audit is not None and preparation_audit.phase!='evaluating':
                preparation_audit.sample(snapshot,telemetry.phase)
            # Every owned physics frame: warmup, model preparation, background
            # setup and scoring. Update before potentially slow model inference.
            if follow_ego:update_spectator(world,ego)
            return snapshot
        advance()
        agent=create_model(spec,world_plan,gps_plan,'127.0.0.1',int(os.environ['CARLA_PORT']))
        images.configure(agent.sensors())
        if getattr(agent,'owns_calibrated_sensors',False):
            agent.attach_calibrated_sensors(world,ego)
            from rtb_native.models import capture_calibrated_inputs
            capture_calibrated_inputs(agent,images)
        else:
            rig=SensorRig(world,ego,agent.sensors(),max(30.,float(spec.get('sensor_timeout_s',2.))))
            agent.sensor_interface.rig=rig
        save(out/'sensor_contract.json',dict(framework='rtb_native',sensors=agent.sensors()))
        telemetry.phase='sensor_preparation'
        for _ in range(10):advance()
        # Input capture starts with rolling takeover; stationary sensor/model
        # warmup is preparation, not algorithm driving input evidence.
        capture_enabled=images.enabled
        images.enabled=False
        preparation=[]
        if hasattr(agent,'takeover_ready'):
            agent._hqj_preparing=True
            try:
                while not agent.takeover_ready():
                    if len(preparation)>=200:raise RuntimeError('Model did not finish preparation')
                    apply_control(client,ego,carla.VehicleControl(brake=1.))
                    frame=advance().frame
                    preview=agent()
                    preparation.append(dict(frame=frame,ready=agent.takeover_ready(),applied='stationary_setup_hold',
                        preview=dict(throttle=preview.throttle,brake=preview.brake,steer=preview.steer)))
            finally:agent._hqj_preparing=False;agent._hqj_last=None
        save(out/'takeover_preparation.json',preparation)
        images.enabled=capture_enabled
        telemetry.phase='ego_stabilization'
        agent._hqj_episode_epoch=RuntimeContext.time
        def model_step():
            apply_control(client,ego,agent())
        def assign_velocity(velocity):
            result=client.apply_batch_sync([carla.command.ApplyTargetVelocity(ego.id,velocity)],False)
            if len(result)!=1 or result[0].has_error():raise RuntimeError('Initial velocity command failed: '+str(result))
        guard_armed=True
        sim_start=RuntimeContext.time
        from rtb_native.preparation_audit import PreparationAudit
        preparation_audit=PreparationAudit(out,world,ego,carla)
        preparation_audit.sample(world.get_snapshot(),'before_velocity_assignment')
        start_contract=rolling_start(ego,metadata,advance,model_step,
            lambda:apply_control(client,ego,carla.VehicleControl()),
            int(os.environ.get('RTB_EGO_STABILIZATION_TICKS','5')),carla.Vector3D,assign_velocity=assign_velocity)
        save(out/'start_contract.json',dict(start_contract,stage='before_background',
            preparation_policy=config['preparation_policy'],
            native_preparation_frames=len(preparation),fixed_delta_seconds=limits.fixed_delta_seconds))
        print('RTB_EGO_READY target_kmh=%.2f observed_kmh=%.2f stabilization_ticks=%s; starting background' %
            (start_contract['target_initial_speed_kmh'],start_contract['samples'][-1]['speed_kmh'],
             start_contract['stabilization_ticks']),flush=True)
        telemetry.phase='background_setup'
        background=BackgroundProcess(client,ego,advance,agent,out,model_step=model_step)
        preparation_audit.sample(world.get_snapshot(),'background_ready')
        preparation_audit.phase='evaluating'
        logger=RuntimeFrameLogger(out,SimpleNamespace(scene_id=metadata['scenario_id']),config,carla_module=carla)
        logger.attach_collision_sensor(carla,world,ego)
        save(out/'navigation.json',dict(world=[dict(x=t.location.x,y=t.location.y,z=t.location.z,command=c.name) for t,c in world_plan],
            gps=[dict(position=g,command=c.name) for g,c in gps_plan],source='CARLA map planner between preserved RTB navigation endpoints including elevation; not metric reference trajectory'))
        save(out/'start_contract.json',dict(start_contract,framework='rtb_native',stage='scoring_started',
            preparation_policy=config['preparation_policy'],
            observed_initial_speed_kmh=ego.get_velocity().length()*3.6,background_setup_motion=background.setup_motion,
            setup_ticks=background.setup_ticks,native_preparation_frames=len(preparation),fixed_delta_seconds=.05))
        audit=audit_imports();save(out/'import_audit.json',audit)
        monitor=StallMonitor(limits)
        sim_start=RuntimeContext.time
        max_progress=0.
        telemetry.phase='evaluating'
        while ticks<limits.max_ticks:
            snapshot=advance()
            if not ego.is_alive:reason='ego_destroyed';break
            pos=ego.get_location();v=ego.get_velocity()
            if monitor.update(snapshot.timestamp.elapsed_seconds,(pos.x,pos.y),math.hypot(v.x,v.y)):
                reason='ego_stalled';break
            control=agent()
            apply_control(client,ego,control)
            ticks+=1
            logger.log_tick(world,ego,control,actor_radius_m=120.)
            progress,length=route_progress(pos,world_plan)
            max_progress=max(max_progress,progress)
            arrival=observe_goal(config,(pos.x,pos.y),snapshot.frame)
            # Background acknowledges this same owned frame before arrival:
            # an observed out-of-bounds failure wins a same-frame conflict.
            event=background.step(snapshot.frame)
            if event['kind']=='finished':
                evidence=event['evidence']
                save(out/'background_terminal.json',evidence)
                reason=evidence['reason']
                if reason in ('ego_out_of_bounds','out_of_bounds'):
                    status='failed'
                elif arrival:
                    reason='ego_reached_goal';status='completed';goal_evidence=arrival
                elif reason=='ego_reached_goal':
                    reason='authored_goal_before_configured_endpoint';status='failed'
                elif reason=='background_finished':
                    raise RuntimeError('Background returned without explicit terminal evidence')
                break
            if arrival:
                goal_evidence=arrival;reason='ego_reached_goal';status='completed'
                break
            synchronization.write(json.dumps(dict(frame=snapshot.frame,background_ack=True,ego_control_applied=True))+'\n')
            synchronization.flush()
            if int(os.environ.get('HQJ_DIAGNOSTIC_TICKS','0')) and ticks>=int(os.environ['HQJ_DIAGNOSTIC_TICKS']):
                reason='diagnostic_window';status='diagnostic';break
            if ticks%100==0:print('RTB_NATIVE_TICK',ticks,'progress_m',round(max_progress,2),flush=True)
        else:reason='max_ticks'
    except ObservedLimitFailure as exc:
        status='failed';reason=exc.evidence['reason'];failure_evidence=exc.evidence
        save(out/'failure_evidence.json',failure_evidence)
        # Retain the observed terminal state, including failures before scoring startup.
        try:
            if logger is None:
                logger=RuntimeFrameLogger(out,SimpleNamespace(scene_id=metadata['scenario_id']),config,carla_module=carla)
            logger.log_tick(world,ego,ego.get_control(),actor_radius_m=120.)
            ticks+=1
        except Exception:
            error=traceback.format_exc();print(error,flush=True)
        print('RTB_ALGORITHM_LIMIT '+json.dumps(failure_evidence),flush=True)
    except KeyboardInterrupt:
        status='interrupted';reason='user_interrupt';error='interrupted'
    except Exception:
        error=traceback.format_exc();print(error,flush=True)
    finally:
        cleanup_errors=[]
        if telemetry is not None:
            try:telemetry.close(status,reason)
            except Exception:print('Telemetry cleanup failed',flush=True)
        summary=dict(scene_id=metadata['scenario_id'],status=status,termination_reason=reason,ticks=ticks,
            elapsed_wall_seconds=time.time()-started,elapsed_sim_seconds=RuntimeContext.time-(sim_start or RuntimeContext.time),
            runtime_framework='RoadTailBench native',output_dir=str(out),error=error,goal_evidence=goal_evidence,
            failure_evidence=failure_evidence,algorithm_run_limits=config['algorithm_run_limits'],
            completion_policy=config['completion_policy'],route_goal_tolerance_m=config['route_goal_tolerance_m'])
        phase('cleanup')
        if preparation_audit is not None:
            try:preparation_audit.close()
            except Exception:cleanup_errors.append(traceback.format_exc())
        cleanup=teardown_episode(world,ego,agent,rig,background,logger,tm,summary)
        save(out/'cleanup_lifecycle.json',cleanup)
        cleanup_errors.extend(cleanup['errors'])
        if background is not None:
            save(out/'background_exit.json',dict(returncode=background.process.returncode))
        if logger is None or not (out/'leaderboard_run_summary.json').is_file():
            save(out/'leaderboard_run_summary.json',summary)
        try:save(out/'import_audit.json',audit_imports())
        except Exception:cleanup_errors.append(traceback.format_exc())
        synchronization.close()
        save(out/'input_images_manifest.json',images.manifest())
        RuntimeContext.image_writer=None
        if cleanup_errors:
            save(out/'cleanup_errors.json',cleanup_errors)
            for message in cleanup_errors:print(message,flush=True)
            error=error or 'Runtime cleanup/result-writing failed'
    return 0 if error is None else 1


if __name__=='__main__':sys.exit(episode())
