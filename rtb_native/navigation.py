"""Navigation from RTB endpoints through CARLA's separately licensed map API."""
import math
import json
from pathlib import Path
import re
import hashlib
from enum import IntEnum


class NavigationCommand(IntEnum):
    VOID = -1
    LEFT = 1
    RIGHT = 2
    STRAIGHT = 3
    LANEFOLLOW = 4
    CHANGELANELEFT = 5
    CHANGELANERIGHT = 6


class ScenePreparationRequired(RuntimeError):
    """The external world needs manual preparation; retrying cannot repair it."""


def validate_existing_world(info, town):
    observed=info['map'].split('/')[-1]
    if observed != town:
        raise ScenePreparationRequired('CARLA map mismatch: expected %s, observed %s. '
            'Automatic live map switching is disabled; use an owned server or '
            'stop Play, open the target map and start Play manually.' % (town,observed))
    if info.get('dynamic_actors'):
        raise ScenePreparationRequired('Existing CARLA contains %d dynamic actors/sensors; '
            'start a clean target world before evaluation. No foreign actors were removed.' % len(info['dynamic_actors']))


def scene_world(client, current, town, existing, **load_options):
    """Use the prepared target world; never hot-load a running UE world.

    Pausing physics or ticking cleanup does not fence Unreal's render thread.
    An external editor must already be playing the requested map. Managed
    attempts boot that map in a fresh process, so a mismatch is also an error.
    """
    observed=current.get_map().name.split('/')[-1]
    if existing:
        validate_existing_world(dict(map=current.get_map().name,dynamic_actors=[actor.id for actor in current.get_actors()
            if actor.type_id.startswith(('vehicle.','walker.','sensor.','controller.ai.walker'))]),town)
    elif observed != town:
        raise RuntimeError('CARLA map mismatch: expected %s, observed %s. '
            'Automatic live map switching is disabled; use an owned server or '
            'stop Play, open the target map and start Play manually.' % (town,observed))
    return current


def ego_spawn_transform(metadata, fallback):
    """Use an authored absolute spawn pose when road-layer selection requires it.

    Navigation endpoints describe the road surface. ego_spawn describes the
    actor pose, including clearance, and must not acquire another z offset.
    """
    import carla
    pose = metadata.get('ego_spawn')
    if pose:
        return carla.Transform(carla.Location(**pose['location']),
                               carla.Rotation(**pose.get('rotation', {})))
    return carla.Transform(carla.Location(fallback.location.x, fallback.location.y,
                                          fallback.location.z + .5), fallback.rotation)


def route_samples(plan, spacing=50.0):
    """Preserve the deployed model navigation sampling contract.

    Command transitions and lane-change samples are mandatory; distance is
    counted only on skipped ordinary samples and tested before the next edge.
    This intentionally differs from uniform arc-length resampling.
    """
    selected=[]
    previous=None
    travel=0.
    for index, (_,command) in enumerate(plan):
        lane_change=getattr(command,'name','') in ('CHANGELANELEFT','CHANGELANERIGHT')
        previous_change=getattr(previous,'name','') in ('CHANGELANELEFT','CHANGELANERIGHT')
        keep=(index==0 or lane_change or (previous!=command and not previous_change) or
              travel>spacing or index==len(plan)-1)
        if keep:
            selected.append(index)
            travel=0.
        else:
            a,b=plan[index-1][0].location,plan[index][0].location
            travel+=math.sqrt((b.x-a.x)**2+(b.y-a.y)**2+(b.z-a.z)**2)
        previous=command
    return selected


def georeference(world):
    text = world.get_map().to_opendrive()
    values = {}
    for key in ('lat_0', 'lon_0'):
        match = re.search(r'\+' + key + r'=([-+\d.eE]+)', text)
        values[key] = float(match.group(1)) if match else {'lat_0':42.,'lon_0':2.}[key]
    return values['lat_0'], values['lon_0']


def make_navigation(world, metadata, hop=1.0, audit_path=None):
    import carla
    # CARLA's PythonAPI supplies agents.navigation, licensed separately under MIT.
    from agents.navigation.global_route_planner import GlobalRoutePlanner
    from networkx import NetworkXNoPath
    route_config=json.loads((Path(__file__).resolve().parents[1]/'config/native_scenes.json').read_text())
    scene=route_config['scenes'][metadata['scenario_id']]
    if scene['town']!=metadata['town']:raise ValueError('Scene/map identity mismatch')
    endpoints=[carla.Location(**{k:float(point[k]) for k in ('x','y','z')}) for point in scene['navigation_endpoints']]
    world_map = world.get_map()
    audit = dict(policy='map_geometry_unrestricted.v1',
                 live_xodr_sha256=hashlib.sha256(world_map.to_opendrive().encode()).hexdigest(),
                 fallback_used=False, added_lanes=[])
    def trace(map_view):
        planner = GlobalRoutePlanner(map_view, sampling_resolution=hop)
        result = []
        for start, end in zip(endpoints, endpoints[1:]):
            result.extend(planner.trace_route(start, end))
        return result
    try:
        try:
            route = trace(world_map)
        except (AttributeError, TypeError, KeyError, IndexError, NetworkXNoPath) as exc:
            from rtb_native.map_topology import CompleteTopologyMap
            audit.update(fallback_used=True, original_error=repr(exc))
            recovered = CompleteTopologyMap(world_map)
            audit['added_lanes'] = recovered.added
            try:
                route = trace(recovered)
            except (AttributeError, TypeError, KeyError, IndexError, NetworkXNoPath) as recovery_error:
                from rtb_native.geometric_navigation import GeometryGraph
                audit['declared_topology_error'] = repr(recovery_error)
                geometry = GeometryGraph(world_map,hop)
                route = geometry.route(endpoints)
                audit.update(geometry_used=True,geometric_connectors=geometry.connectors,
                             direction_restrictions=False,marking_restrictions=False)
        audit['route_points'] = len(route)
    except Exception as exc:
        audit['error'] = repr(exc)
        raise
    finally:
        if audit_path is not None:
            Path(audit_path).write_text(json.dumps(audit, indent=2) + '\n')
    if len(route) < 2:
        raise RuntimeError('CARLA map planner did not connect the RTB endpoints')
    world_plan = route if audit.get('geometry_used') else [(waypoint.transform, command) for waypoint, command in route]
    gps_plan = []
    lat_ref,lon_ref=georeference(world)
    for transform, command in world_plan:
        gps_plan.append((world_to_gps(transform.location,lat_ref,lon_ref),command))
    return world_plan, gps_plan


def route_progress(location, route):
    # Endpoint-aware nearest route projection, no scoring formula here.
    best = (float('inf'), 0.)
    total = 0.
    for (a, _), (b, _) in zip(route, route[1:]):
        x, y = b.location.x-a.location.x, b.location.y-a.location.y
        length = math.hypot(x, y)
        alpha = max(0., min(1., ((location.x-a.location.x)*x + (location.y-a.location.y)*y) / max(length**2, 1e-12)))
        distance = math.hypot(location.x-a.location.x-alpha*x, location.y-a.location.y-alpha*y)
        if distance < best[0]:
            best = distance, total+alpha*length
        total += length
    return best[1], total


def world_to_gps(location,lat_ref,lon_ref):
    radius=6378137.
    scale=math.cos(math.radians(lat_ref))
    origin_y=radius*scale*math.log(math.tan(math.radians(45.+lat_ref/2.)))
    return dict(lon=lon_ref+math.degrees(location.x/(radius*scale)),
        lat=math.degrees(2.*math.atan(math.exp((origin_y-location.y)/(radius*scale))))-90.,z=location.z)
