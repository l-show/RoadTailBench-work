"""Reject empty custom mesh actors even when CARLA returns an actor ID."""
import math


def validate_mesh_actor(blueprint, actor):
    if actor is None or blueprint.id != 'static.prop.mesh':
        return
    box = actor.bounding_box
    center = (box.location.x, box.location.y, box.location.z)
    extent = (box.extent.x, box.extent.y, box.extent.z)
    if not all(math.isfinite(v) for v in center + extent) or max(extent) <= 0 or min(extent) < 0:
        path = str(blueprint.get_attribute('mesh_path'))
        raise RuntimeError('scene_mesh_assignment_failed: empty/nonfinite mesh bounds: ' + path)
