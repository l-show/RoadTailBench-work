"""Execute the authored complete scenario with observer-only scoring hooks.

Unlike algorithm background hosting, ego controls, TM calls, initial velocities,
weather, and actor behavior are NOT filtered. Only endpoint/clock ownership and
observer lifecycle are routed to this attempt. Source files are never rewritten.
"""
import ast
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback
from types import SimpleNamespace

from rtb_native.configuration import ROOT, BENCH
from rtb_native.telemetry import atomic_json, EgoTelemetry
from rtb_native.worker import update_spectator
from rtb_native.traffic import redirect_autopilot, AttemptTraffic
from rtb_native.contracts import EpisodeLimits, episode_time_policy, EXPERT_ACTOR_PRESENCE_POLICY, EXPERT_CLEANUP_POLICY
from rtb_native.scene_clock import redirect_scene_clock, scene_clock_namespace
from rtb_native.goal import goal_config, observe_goal


class ExpertFinished(BaseException):
    pass


def prepare_expert_source(path):
    """Redirect hard exits to unwinding so the canonical logger can finalize."""
    source=path.read_text(encoding='utf-8-sig')
    # Known original RTB009 header typo; runtime-only lexical correction,
    # provenance still hashes the untouched authored source.
    if source.startswith('wimport carla'):source=source[1:]
    tree=ast.parse(source,filename=str(path))
    main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
    class FrameLoops(ast.NodeVisitor):
        def __init__(self):self.loops=[]
        def visit_While(self,node):
            if any(isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr in ('tick','wait_for_tick') for n in ast.walk(node)):
                self.loops.append(node)
    visitor=FrameLoops();visitor.visit(main)
    if len(visitor.loops)!=1:raise ValueError('Expert frame loop requires explicit review: '+str(path))
    target=visitor.loops[0]
    class ExitHooks(ast.NodeTransformer):
        def visit_FunctionDef(self,node):
            result=self.generic_visit(node)
            if node.name=='finish_scene' and any(isinstance(child,ast.Call) and
                    isinstance(child.func,ast.Name) and child.func.id=='destroy_scene_actors'
                    for child in ast.walk(node)):
                result.body.insert(0,ast.Expr(ast.Call(
                    ast.Name('_rtb_expert_before_cleanup',ast.Load()),[],[])))
            if node is main:
                for statement in result.body:
                    if isinstance(statement,ast.Try) and statement.finalbody:
                        statement.finalbody.insert(0,ast.Expr(ast.Call(
                            ast.Name('_rtb_expert_before_cleanup',ast.Load()),[],[])))
            return result
        def visit_While(self,node):
            result=self.generic_visit(node)
            if node is target:
                return [ast.Expr(ast.Call(ast.Name('_rtb_expert_ready',ast.Load()),[],[])),result]
            return result
        def visit_Call(self,node):
            self.generic_visit(node)
            # CARLA Vehicle.set_autopilot connects directly to a TM port; it
            # does not use Client.get_trafficmanager. Redirect only its port,
            # preserving the authored enabled flag and all driving controls.
            redirect_autopilot(node, '_rtb_expert_tm_port')
            redirect_scene_clock(node)
            if isinstance(node.func,ast.Attribute) and isinstance(node.func.value,ast.Name):
                if (node.func.value.id,node.func.attr) in (('os','_exit'),('sys','exit')):
                    node.func=ast.Name('_rtb_expert_exit',ast.Load())
            return node
    return ast.fix_missing_locations(ExitHooks().visit(tree))


class ExpertWorld:
    def __init__(self,world,metadata,out,carla):
        self.world,self.metadata,self.out,self.carla=world,metadata,Path(out),carla
        self.owned={};self.ego=None;self.logger=None;self.telemetry=None
        self.ticks=0;self.sim_start=None;self.last_sim=None
        self.preparation_ticks=0
        self.reason='script_exit';self.status='completed';self.error=None
        self.saw_ego=False
        self.scoring=False
        self.goal_settings=goal_config(os.environ.get('RTB_GOAL_TOLERANCE_M','10'))
        self.goal_evidence=None
        self.client_factory=getattr(carla,'Client',None)
        self.traffic_manager=None
        self.cleanup_prepared=False
        self.ego_snapshot_seen=False
        self.ego_presence_audit=dict(policy=EXPERT_ACTOR_PRESENCE_POLICY)

    def prepare_cleanup(self):
        """Fence attempt-owned callbacks/TM before authored actor destruction."""
        if self.cleanup_prepared:return
        if self.telemetry:
            self.telemetry.finished.set()
            self.telemetry.thread.join(timeout=3.)
        sensor=getattr(self.logger,'_collision_sensor',None)
        if sensor is not None and sensor.is_alive:sensor.stop()
        if self.traffic_manager is not None:
            if hasattr(self,'attempt_traffic'):
                self.attempt_traffic.close()
            else:self.traffic_manager.shut_down()
            self.traffic_manager=None
        elif hasattr(self,'attempt_traffic'):
            self.attempt_traffic.close()
        self.cleanup_prepared=True

    def ready(self):
        if self.ego is None:
            raise RuntimeError('Expert frame loop entered without an identifiable ego')
        self.scoring=True
        if self.telemetry:self.telemetry.phase='expert_script'

    def __getattr__(self,name):return getattr(self.world,name)

    def is_ego(self,blueprint,transform):
        role=str(blueprint.get_attribute('role_name')) if blueprint.has_attribute('role_name') else ''
        if role in ('hero','ego'):return True
        expected=self.metadata.get('ego_type_id') or self.metadata.get('ego_model')
        start=self.metadata['ego_start']['location']
        return blueprint.id==expected and math.hypot(transform.location.x-start['x'],transform.location.y-start['y'])<=float(self.metadata.get('ego_start_match_radius_m',8.))

    def spawn(self,method,blueprint,transform,*args,**kwargs):
        actor=getattr(self.world,method)(blueprint,transform,*args,**kwargs)
        if actor is not None:
            self.owned[actor.id]=actor
            from rtb_native.mesh_integrity import validate_mesh_actor
            validate_mesh_actor(blueprint, actor)
            if self.ego is None and self.is_ego(blueprint,transform):self.attach_ego(actor)
        return actor

    def spawn_actor(self,*args,**kwargs):return self.spawn('spawn_actor',*args,**kwargs)
    def try_spawn_actor(self,*args,**kwargs):return self.spawn('try_spawn_actor',*args,**kwargs)

    def attach_ego(self,ego):
        from leaderboard.runtime.frame_logger import RuntimeFrameLogger
        self.ego=ego;self.saw_ego=True
        config=dict(self.metadata,ego_mode='scene_ego',route_id=self.metadata['scenario_id'],
                    runtime_framework='RoadTailBench native',evaluation_kind='expert_replay',
                    **self.goal_settings,
                    episode_time_policy=episode_time_policy(),
                    expert_actor_presence_policy=EXPERT_ACTOR_PRESENCE_POLICY,
                    expert_cleanup_policy=EXPERT_CLEANUP_POLICY,
                    render_mode=os.environ.get('RTB_RENDER_MODE','offscreen'),
                    script_path=str(BENCH/'scenarios'/(self.metadata['scenario_id'].rstrip('E')+'.py')))
        self.logger=RuntimeFrameLogger(self.out,SimpleNamespace(scene_id=self.metadata['scenario_id']),config,carla_module=self.carla)
        self.logger.attach_collision_sensor(self.carla,self.world,ego)
        self.telemetry=EgoTelemetry(self.out,'127.0.0.1',int(os.environ['CARLA_PORT']),ego.id,
            client_factory=self.client_factory)
        self.telemetry.phase='expert_preparation';self.telemetry.start()
        # Keep real CARLA actor objects so scripted control/batch APIs are intact.
        return ego

    def check_ego_presence(self,snapshot,after_tick=False):
        """A spawn is registered before its first physics snapshot exists.

        Never read snapshot-backed is_alive until this actor is in a snapshot.
        The one normal authored tick must then expose it; no retry ticks are
        inserted, and disappearance after observation still ends the script.
        """
        if self.ego is None:return
        present=snapshot.find(self.ego.id) is not None
        if present:
            if not self.ego_snapshot_seen:
                self.ego_presence_audit.update(actor_id=self.ego.id,
                    first_snapshot_frame=snapshot.frame,preparation_ticks=self.preparation_ticks,
                    scoring=self.scoring)
                atomic_json(self.out/'expert_actor_presence.json',self.ego_presence_audit)
            self.ego_snapshot_seen=True
            if self.ego.is_alive:return
        elif not self.ego_snapshot_seen:
            if not after_tick and self.world.get_actor(self.ego.id) is not None:
                self.ego_presence_audit.update(actor_id=self.ego.id,
                    registered_before_first_snapshot=True,registration_snapshot_frame=snapshot.frame)
                atomic_json(self.out/'expert_actor_presence.json',self.ego_presence_audit)
                return
            self.ego_presence_audit.update(actor_id=self.ego.id,
                missing_snapshot_frame=snapshot.frame,after_tick=after_tick)
            atomic_json(self.out/'expert_actor_presence.json',self.ego_presence_audit)
            raise RuntimeError('Expert ego %s missing %s' % (self.ego.id,
                'from first physics snapshot' if after_tick else 'from actor registry before first snapshot'))
        self.reason='ego_destroyed';raise ExpertFinished()

    def apply_settings(self,settings):
        # Authored final cleanup can request async; defer that until logging and
        # evaluator collision sensor cleanup have completed.
        if not settings.synchronous_mode and self.saw_ego:return self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = EpisodeLimits().fixed_delta_seconds
        if os.environ.get('RTB_RENDER_MODE')=='no-rendering':settings.no_rendering_mode=True
        return self.world.apply_settings(settings)

    def get_spectator(self):
        from rtb_native.background import ReadOnlyActor
        return ReadOnlyActor(self.world.get_spectator())

    def wait_for_tick(self,*args,**kwargs):
        # Authored scripts are the clock owner in this isolated process.
        self.tick(*args,**kwargs)
        return self.world.get_snapshot()

    def tick(self,*args,**kwargs):
        if (self.out/'stop_request.json').exists():
            self.reason='user_interrupt';self.status='interrupted';raise ExpertFinished()
        self.check_ego_presence(self.world.get_snapshot())
        frame=self.world.tick(*args,**kwargs)
        if not self.scoring:self.preparation_ticks+=1
        snapshot=self.world.get_snapshot()
        self.check_ego_presence(snapshot,after_tick=True)
        if self.scoring and self.ego is not None:
            now=float(snapshot.timestamp.elapsed_seconds)
            if self.sim_start is None:self.sim_start=now
            self.last_sim=now
            self.logger.log_tick(self.world,self.ego,self.ego.get_control(),actor_radius_m=120.)
            self.ticks+=1
            if os.environ.get('RTB_FOLLOW_EGO','1')=='1':update_spectator(self.world,self.ego)
            # Same configured endpoint/tolerance as algorithms and scoring;
            # leave the expert's authored controls intact.
            loc=self.ego.get_location()
            self.goal_evidence=observe_goal(dict(self.metadata,**self.goal_settings),
                                           (loc.x,loc.y),snapshot.frame)
            if self.goal_evidence:
                self.reason='ego_reached_goal';raise ExpertFinished()
            diagnostic=int(os.environ.get('HQJ_DIAGNOSTIC_TICKS','0'))
            if diagnostic and self.ticks>=diagnostic:
                self.status='diagnostic';self.reason='diagnostic_window';raise ExpertFinished()
            if self.ticks>=EpisodeLimits().max_ticks:
                self.status='failed';self.reason='max_ticks';raise ExpertFinished()
        return frame


class ExpertClient:
    def __init__(self,client,world):
        self.client,self.world=client,world
    def __getattr__(self,name):return getattr(self.client,name)
    def get_world(self):return self.world
    def set_timeout(self,value):return None
    def load_world(self,*args,**kwargs):
        raise RuntimeError('Expert script must use the scene world prepared by the launcher')
    def get_trafficmanager(self,*args):
        manager=self.world.attempt_traffic.get()
        self.world.traffic_manager=manager
        return manager
    def apply_batch_sync(self,commands,do_tick=False):
        result=self.client.apply_batch_sync(commands,False)
        if do_tick:self.world.tick()
        return result


def episode():
    import carla
    out=Path(os.environ['HQJ_RUN_DIR'])
    metadata=json.loads(Path(os.environ['RTB_METADATA_PATH']).read_text())
    scene=metadata['scenario_id'];source=BENCH/'scenarios'/(scene.rstrip('E')+'.py')
    # E metadata selects its own map; script logic remains the authored base.
    tree=prepare_expert_source(source)
    atomic_json(out/'expert_source.json',dict(source=str(source),sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        mode='complete_script_ego_and_background_controls_preserved',variant_map=metadata['town']))
    real_client=carla.Client
    client=real_client('127.0.0.1',int(os.environ['CARLA_PORT']));client.set_timeout(180)
    atomic_json(out/'live_state.json',dict(phase='loading_map',updated_at=time.time()))
    current=client.get_world()
    from rtb_native.navigation import scene_world
    world=scene_world(client,current,metadata['town'],os.environ.get('RTB_EXISTING_CARLA')!='0')
    settings=world.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=.05
    settings.no_rendering_mode=os.environ.get('RTB_RENDER_MODE')=='no-rendering'
    world.apply_settings(settings)
    sys.path.insert(0,str(source.parent))
    view=ExpertWorld(world,metadata,out,carla)
    view.attempt_traffic=AttemptTraffic(client,world,int(os.environ['RTB_TM_PORT']))
    carla.Client=lambda *a,**kw:ExpertClient(client,view)
    started=time.time()
    def finish(*args,**kwargs):raise ExpertFinished()
    namespace=dict(__name__='rtb_expert_scenario',__file__=str(source),_rtb_expert_exit=finish,_rtb_expert_ready=view.ready,
        _rtb_expert_tm_port=lambda:int(os.environ['RTB_TM_PORT']),
        _rtb_expert_set_autopilot=view.attempt_traffic.set_autopilot,
        _rtb_expert_before_cleanup=view.prepare_cleanup)
    namespace.update(scene_clock_namespace(world))
    try:
        exec(compile(tree,str(source),'exec'),namespace)
        for key in ('AUDI_EGO_END_XY','_RTB_OPT_EGO_GOAL_XY'):
            if namespace.get(key) is not None:
                atomic_json(out/'expert_endpoint.json',dict(source='run_snapshot.ego_end',
                    metadata_endpoint=metadata.get('ego_end'),**view.goal_settings,
                    authored_constant=dict(key=key,xy=list(namespace[key]),
                        radius_m=namespace.get('AUDI_EGO_END_RADIUS_M')),authored_constant_used_for_arrival=False))
                break
        namespace['main']()
    except ExpertFinished:pass
    except KeyboardInterrupt:view.status='interrupted';view.reason='user_interrupt';view.error='interrupted'
    except SystemExit as exc:
        if exc.code not in (0,None):view.status='failed';view.reason='script_error';view.error=str(exc)
    except BaseException:
        view.status='failed';view.reason='exception';view.error=traceback.format_exc();print(view.error,flush=True)
    finally:
        carla.Client=real_client
        view.prepare_cleanup()
        if not view.saw_ego:
            view.status='failed';view.reason='ego_not_spawned';view.error=view.error or 'Expert script did not spawn an identifiable ego'
        elif view.ticks==0 and view.status not in ('interrupted','diagnostic'):
            view.status='failed';view.reason='expert_no_scored_frames'
            view.error=view.error or 'Expert script exited before scoring; inspect evaluator.log for caught script errors'
        elif view.reason=='script_exit' and view.ego is not None and not view.ego.is_alive:
            view.reason='ego_destroyed'
        if (out/'stop_request.json').exists():view.status='interrupted';view.reason='user_interrupt'
        summary=dict(scene_id=scene,status=view.status,termination_reason=view.reason,ticks=view.ticks,error=view.error,
            ego_mode='scene_ego',runtime_framework='RoadTailBench native',evaluation_kind='expert_replay',
            preparation_ticks=view.preparation_ticks,initial_speed_mode='authored_expert_script',
            expert_actor_presence_policy=EXPERT_ACTOR_PRESENCE_POLICY,
            expert_cleanup_policy=EXPERT_CLEANUP_POLICY,
            **view.goal_settings,goal_evidence=view.goal_evidence,
            render_mode=os.environ.get('RTB_RENDER_MODE','offscreen'),
            scenario_stdout_log=str(out/'evaluator.log'),
            output_dir=str(out),elapsed_wall_seconds=time.time()-started,
            elapsed_sim_seconds=(view.last_sim-view.sim_start) if view.sim_start is not None else 0.)
        if view.telemetry:view.telemetry.close(view.status,view.reason)
        # Collect only the same canonical record/metrics implementation.
        errors=[]
        try:
            if view.logger:view.logger.close(summary)
            else:atomic_json(out/'leaderboard_run_summary.json',summary)
        except Exception:
            view.error=traceback.format_exc();summary['error']=view.error
            atomic_json(out/'leaderboard_run_summary.json',summary)
        for actor in reversed(list(view.owned.values())):
            try:
                current=world.get_actor(actor.id)
                if current is not None and current.is_alive:current.destroy()
            except Exception as exc:errors.append(str(exc))
        try:
            world.tick(5.)
            settings=world.get_settings();settings.synchronous_mode=False;settings.fixed_delta_seconds=None;world.apply_settings(settings)
        except Exception as exc:errors.append(str(exc))
        if errors:atomic_json(out/'cleanup_errors.json',errors)
    return 1 if view.error else 130 if view.status=='interrupted' else 0


if __name__=='__main__':sys.exit(episode())
