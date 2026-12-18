"""RoadTailBench scenario hosting with evaluator-owned ego and clock.

Only the supplied RoadTailBench scene source executes here. Its actor behavior
is preserved; simulator/ego ownership is provided by this new runtime.
"""
import ast
import hashlib
import json
import os
import re
from pathlib import Path
import socket
import sys
import time
from rtb_native.traffic import redirect_autopilot, AttemptTraffic
from rtb_native.scene_clock import redirect_scene_clock, scene_clock_namespace

BACKGROUND_HOST_POLICY = 'native_actor_attachment_external_ego_terminal.v3'
AUTHORED_TERMINAL_POLICY = 'explicit_joint_ego_npc_endpoint.v1'


class ReadOnlyActor:
    def __init__(self, actor):
        object.__setattr__(self, 'actor', actor)

    def __getattr__(self, name):
        if name.startswith(('set_', 'apply_', 'enable_', 'disable_')) or name in ('destroy', 'stop'):
            return lambda *a, **kw: None
        return getattr(self.actor, name)

    @property
    def id(self):
        # Keep native Actor identity at CARLA batch constructor boundaries.
        return self.actor

    def __bool__(self):
        return bool(self.actor.is_alive)


class ActorViews:
    def __init__(self, actors, world):
        self.actors, self.world = actors, world

    def __iter__(self):
        return (self.world.view(a) for a in self.actors)

    def __len__(self):
        return len(self.actors)

    def __getitem__(self, index):
        return self.world.view(self.actors[index])

    def filter(self, pattern):
        return ActorViews(self.actors.filter(pattern), self.world)

    def find(self, actor_id):
        return self.world.view(self.actors.find(actor_id))


class ScenarioWorld:
    def __init__(self, world, ego, metadata, exchange):
        self.world, self.ego, self.metadata, self.exchange = world, ego, metadata, exchange
        self.ego_view = ReadOnlyActor(ego)
        self.owned = {}
        self.attachments = []
        self.phase = 'setup'

    def __getattr__(self, name):
        return getattr(self.world, name)

    def view(self, actor):
        if actor is None:
            return None
        if actor.id == self.ego.id:
            return self.ego_view
        if actor.type_id.startswith('sensor.') and actor.id not in self.owned:
            return ReadOnlyActor(actor)
        return actor

    def get_actor(self, actor_id):
        return self.view(self.world.get_actor(actor_id))

    def get_actors(self, *args):
        return ActorViews(self.world.get_actors(*args), self)

    def get_spectator(self):
        # The episode host owns the observer; scene scripts must not overwrite
        # its chase view (or a manually selected view with --no-follow-ego).
        return ReadOnlyActor(self.world.get_spectator())

    def is_ego_request(self, blueprint, transform):
        role = str(blueprint.get_attribute('role_name')) if blueprint.has_attribute('role_name') else ''
        if role in ('hero', 'ego'):
            return True
        expected = self.metadata.get('ego_type_id', self.metadata.get('ego_model'))
        start = self.metadata['ego_start']['location']
        return blueprint.id == expected and ((transform.location.x-start['x'])**2 +
            (transform.location.y-start['y'])**2) <= float(self.metadata.get('ego_start_match_radius_m',8.))**2

    def spawn(self, method, blueprint, transform, *args, **kwargs):
        if self.is_ego_request(blueprint, transform):
            return self.ego_view
        # CARLA's C++ binding accepts native Actors, not our read-only view.
        # Unwrap only the attachment argument; scene access to ego stays protected.
        if args and isinstance(args[0], ReadOnlyActor):
            args = (args[0].actor,) + args[1:]
        if isinstance(kwargs.get('attach_to'), ReadOnlyActor):
            kwargs['attach_to'] = kwargs['attach_to'].actor
        actor = getattr(self.world, method)(blueprint, transform, *args, **kwargs)
        parent = kwargs.get('attach_to', args[0] if args else None)
        if parent is not None:
            self.attachments.append(dict(blueprint=blueprint.id, parent_actor_id=parent.id,
                actor_id=actor.id if actor is not None else None, attached_to_ego=parent is self.ego))
        if actor is not None:
            self.owned[actor.id] = actor
            from rtb_native.mesh_integrity import validate_mesh_actor
            validate_mesh_actor(blueprint, actor)
        return actor

    def spawn_actor(self, *args, **kwargs):
        return self.spawn('spawn_actor', *args, **kwargs)

    def try_spawn_actor(self, *args, **kwargs):
        return self.spawn('try_spawn_actor', *args, **kwargs)

    def apply_settings(self, settings):
        return self.world.get_settings()

    def set_weather(self, weather):
        # Metadata sets the episode weather; scenario writes were already
        # suppressed by the legacy deployment contract as well.
        return None

    def ready(self):
        self.exchange(dict(kind='ready', owned_actor_ids=list(self.owned)))
        self.phase = 'running'

    def tick(self, *args, **kwargs):
        reply = self.exchange(dict(kind='init_tick' if self.phase == 'setup' else 'step',
                                   owned_actor_ids=list(self.owned)))
        deadline = time.monotonic()+20
        while time.monotonic()<deadline:
            snapshot = self.world.get_snapshot()
            if snapshot.frame == reply['frame']:
                return snapshot.frame
            if snapshot.frame > reply['frame']:
                raise RuntimeError('Scenario missed frame %s' % reply['frame'])
            time.sleep(.001)
        raise TimeoutError('Scenario client snapshot did not synchronize')

    def cleanup(self):
        for actor in reversed(list(self.owned.values())):
            try:
                if actor.is_alive:
                    actor.destroy()
            except RuntimeError:
                pass


class ScenarioTraffic:
    def __init__(self, manager, ego):
        self.manager, self.ego = manager, ego

    def __getattr__(self, name):
        method = getattr(self.manager, name)
        if name == 'set_synchronous_mode':
            return lambda *a, **k: None
        if not callable(method):
            return method
        def invoke(*args, **kwargs):
            if args and (isinstance(args[0], ReadOnlyActor) or args[0] is self.ego):
                return None
            return method(*args, **kwargs)
        return invoke


class ScenarioClient:
    def __init__(self, client, world):
        self.client, self.world = client, world
        self.traffic = AttemptTraffic(client,world.world,int(os.environ['RTB_TM_PORT']))

    def __getattr__(self, name):
        return getattr(self.client, name)

    def get_world(self):
        return self.world

    def get_trafficmanager(self, port=8000):
        return ScenarioTraffic(self.traffic.get(), self.world.ego)

    def set_autopilot(self, actor, enabled=True):
        if isinstance(actor,ReadOnlyActor) or actor is self.world.ego:return None
        return self.traffic.set_autopilot(actor,enabled)

    def commands(self, commands):
        protected = {a.id for a in self.world.world.get_actors().filter('sensor.*') if a.id not in self.world.owned}
        protected.add(self.world.ego.id)
        safe = []
        for command in commands:
            value = getattr(command, 'actor_id', None)
            value = value.id if hasattr(value, 'id') else value
            if value not in protected:
                safe.append(command)
        return safe

    def apply_batch(self, commands):
        return self.client.apply_batch(self.commands(commands))

    def apply_batch_sync(self, commands, do_tick=False):
        return self.client.apply_batch_sync(self.commands(commands), False)


def delegate_reviewed_ego_terminal(tree, source):
    """Omit reviewed expert-only ego loops in algorithm hosting, never NPC logic.

    These blocks calculate expert PID targets and terminate the entire scene on
    lookahead completion/off-road. The external evaluator already owns ego
    control, goal, stall and reference-distance termination. Match the complete
    reviewed block and fail closed if the source structure changes.
    """
    reviewed = {
        'RTB019_scene_ego': ('ego_vehicle', 'EGO_TRAJECTORY', 'apply_pid_control'),
        'RTB026_scene_ego': ('impala', 'IMPALA_TRAJECTORY', 'extract_dynamic_lookahead'),
        'RTB078_scene_ego': ('v3', 'EGO_PATH', 'get_target_from_trajectory'),
    }
    spec = reviewed.get(source.stem)
    if source.stem == 'RTB080_scene_ego':
        # This script uses one shared PID loop for NPCs and ego. Skip only the
        # explicitly tagged ego item; leave every NPC statement in order.
        main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
        matches = [n for n in ast.walk(main) if isinstance(n, ast.For)
                   and isinstance(n.target, ast.Name) and n.target.id == 'v_data'
                   and ast.dump(n.iter) == ast.dump(ast.parse('reversed(active_pid_vehicles)', mode='eval').body)]
        if len(matches) != 1 or hashlib.sha256(ast.get_source_segment(
                source.read_text(), matches[0]).encode()).hexdigest() != '51e03114b22e3a66f42c46dea538945cb1cca5979b074e924f2d0091de4abfb4':
            raise ValueError('Reviewed ego lifecycle block changed: ' + str(source))
        matches[0].body.insert(0, ast.parse("if v_data.get('is_ego'):\n    continue").body[0])
        return tree
    if spec is None:
        return tree
    actor, trajectory, target_function = spec
    main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
    matches = []
    for node in ast.walk(main):
        active = 'ego_active' if source.stem == 'RTB019_scene_ego' else actor
        if not isinstance(node, ast.If) or ast.dump(node.test) != ast.dump(
                ast.parse('%s and %s.is_alive' % (active, actor), mode='eval').body):
            continue
        if (any(isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == target_function
                for n in ast.walk(node)) and
                any(isinstance(n, ast.Name) and n.id == trajectory for n in ast.walk(node))):
            matches.append(node)
    if len(matches) != 1 or matches[0].orelse:
        raise ValueError('Reviewed ego lifecycle block changed: ' + str(source))
    target = matches[0]
    expected = {'RTB019_scene_ego': '5d3ca8c54b3b379256050fda1588c1e042c93d4ba3bdf8e3f24f570e12de9adf',
                'RTB026_scene_ego': '7ecf39f709fcc6cff0029b90f0ba18ff82ea19357195ff439f0171151a9959f3',
                'RTB078_scene_ego': '6b9c45d99dfcb22d27bb34fe46d88d4bc52a2b61e29971518e3ed993d2208997'}
    # Source segments are stable across the pinned Python 3.8/3.11 runtimes;
    # ast.dump differs because subscript Index nodes changed between versions.
    segment = ast.get_source_segment(source.read_text(), target)
    if hashlib.sha256(segment.encode()).hexdigest() != expected[source.stem]:
        raise ValueError('Reviewed ego lifecycle block changed: ' + str(source))
    class Delegate(ast.NodeTransformer):
        def visit_If(self, node):
            if node is target:
                return ast.copy_location(ast.Pass(), node)
            return self.generic_visit(node)
    return Delegate().visit(tree)


def prepare_source(source):
    tree = ast.parse(source.read_text(), filename=str(source))
    tree = delegate_reviewed_ego_terminal(tree, source)
    main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
    # Identify the outer frame loop by its own tick calls. Inner trajectory
    # index loops are not lifecycle loops; finite authored time loops remain finite.
    class FrameLoops(ast.NodeVisitor):
        def __init__(self):self.loops=[]
        def visit_While(self,node):
            # Outermost while loops only; do not descend into nested index loops.
            if any(isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='tick'
                   for n in ast.walk(node)):
                self.loops.append(node)
        def visit_FunctionDef(self,node):
            if node is main:self.generic_visit(node)
    visitor=FrameLoops();visitor.visit(main)
    if len(visitor.loops)!=1:
        raise ValueError('Scene needs explicit lifecycle review: '+str(source))
    target=visitor.loops[0]
    class Instrument(ast.NodeTransformer):
        def visit_While(self, node):
            result = self.generic_visit(node)
            if node is target:
                return [ast.Expr(ast.Call(ast.Name('_rtb_native_ready', ast.Load()), [], [])),result]
            return result
        def visit_Call(self, node):
            self.generic_visit(node)
            redirect_autopilot(node, '_rtb_native_tm_port')
            redirect_scene_clock(node)
            if isinstance(node.func,ast.Attribute) and node.func.attr == 'DestroyActor':
                node.func = ast.Name('_rtb_native_destroy_command',ast.Load())
            return node
    return ast.fix_missing_locations(Instrument().visit(tree))


class TerminalEvidence:
    """Observe explicit authored terminal messages, never generic finally cleanup."""
    def __init__(self, stream):
        self.stream, self.buffer, self.evidence = stream, '', None

    def write(self, text):
        self.stream.write(text)
        self.buffer += text
        while '\n' in self.buffer:
            line, self.buffer = self.buffer.split('\n',1)
            if (line.strip()=='[场景结束] 主车和背景车均已到达各自终点附近。' or
                    re.search(r'(?:ego|自车|EGO)[^\n]*(?:reached[^\n]*(?:endpoint|goal)|到达[^\n]*终点)',line,re.I)):
                if not re.search(r'未到达|没有到达|not reached|failed',line,re.I):
                    self.evidence = dict(reason='ego_reached_goal', source='authored_scene_terminal', text=line[-1000:])
            elif re.search(r'(?:ego|自车)[^\n]*(?:out.of.bounds|destroyed|出界|越界|销毁)',line,re.I):
                self.evidence = dict(reason='ego_out_of_bounds', source='authored_scene_terminal', text=line[-1000:])
        return len(text)

    def flush(self):self.stream.flush()

    def __getattr__(self, key):return getattr(self.stream,key)


def main():
    import carla
    root = Path(os.environ['RTB_WORKSPACE'])
    scene = os.environ['RTB_SCENE_ID']
    metadata = json.loads((root/'RoadTailBench/metadata'/(scene+'.json')).read_text())
    source = root/'RoadTailBench/scene_ego'/(scene.rstrip('E')+'_scene_ego.py')
    connection = socket.socket(fileno=int(os.environ['HQJ_SYNC_FD']))
    connection.settimeout(180)
    stream = connection.makefile('rwb',buffering=0)
    def exchange(event):
        stream.write((json.dumps(event)+'\n').encode())
        reply = stream.readline()
        if not reply:
            raise KeyboardInterrupt('RTB episode host closed')
        reply = json.loads(reply)
        if reply['kind'] == 'stop':
            raise KeyboardInterrupt('RTB episode complete')
        return reply
    client = carla.Client('127.0.0.1',int(os.environ['CARLA_PORT']))
    client.set_timeout(30)
    world = client.get_world()
    initial = exchange(dict(kind='init_tick'))
    deadline=time.monotonic()+20
    while world.get_snapshot().frame < initial['frame']:
        if time.monotonic()>deadline:raise TimeoutError('Initial background snapshot missing')
        time.sleep(.001)
    ego = world.get_actor(int(os.environ['RTB_NATIVE_EGO_ID']))
    if ego is None:
        raise RuntimeError('RTB ego unavailable')
    view = ScenarioWorld(world,ego,metadata,exchange)
    proxy = ScenarioClient(client,view)
    original = carla.Client
    carla.Client = lambda *args,**kwargs: proxy
    sys.path.insert(0,str(source.parent))
    def destroy_command(actor):
        if isinstance(actor,ReadOnlyActor):actor=actor.actor
        return carla.command.DestroyActor(actor)
    namespace=dict(__name__='rtb_native_scene',__file__=str(source),_rtb_native_ready=view.ready,
                   _rtb_native_destroy_command=destroy_command,
                   _rtb_native_tm_port=lambda:int(os.environ['RTB_TM_PORT']),
                   _rtb_native_set_autopilot=proxy.set_autopilot)
    namespace.update(scene_clock_namespace(world))
    try:
        exec(compile(prepare_source(source),str(source),'exec'),namespace)
        # Preserve the existing reviewed delegation for these standalone hooks.
        # RTB005's expert endpoint cleanup must not end the external
        # algorithm episode before its own route/stall policy.
        hooks={'RTB099':'_rtb_opt_goal_guard','RTB085':'end_scene_now','RTB005':'_rtb_opt_goal_guard',
               'RTB026':'_rtb_opt_goal_guard'}
        if scene.rstrip('E') in hooks:
            hook=hooks[scene.rstrip('E')]
            if not callable(namespace.get(hook)):raise RuntimeError('Scene hook missing: '+hook)
            namespace[hook]=lambda *a,**k:False
        from rtb_native.models import audit_imports
        audit_path=Path(os.environ['HQJ_RUN_DIR'])/'background_import_audit.json'
        audit_path.write_text(json.dumps(audit_imports(),indent=2)+'\n')
        capture=TerminalEvidence(sys.stdout)
        previous_stdout=sys.stdout
        try:
            sys.stdout=capture
            namespace['main']()
        finally:sys.stdout=previous_stdout
        stream.write((json.dumps(dict(kind='finished', evidence=capture.evidence or
            dict(reason='background_finished',source='authored_scene_return')))+'\n').encode())
    finally:
        try:
            from rtb_native.models import audit_imports
            (Path(os.environ['HQJ_RUN_DIR'])/'background_import_audit.json').write_text(json.dumps(audit_imports(),indent=2)+'\n')
            (Path(os.environ['HQJ_RUN_DIR'])/'background_attachment_audit.json').write_text(
                json.dumps(view.attachments,indent=2)+'\n')
        finally:
            carla.Client=original
            proxy.traffic.close()
            view.cleanup()
            stream.close()
            connection.close()


if __name__=='__main__':
    main()
