from types import SimpleNamespace as NS
import pytest
from rtb_native.mesh_integrity import validate_mesh_actor

class Blueprint:
    id = 'static.prop.mesh'
    def get_attribute(self, key): return '/Game/missing'

def actor(extent, center=(0,0,0)):
    return NS(bounding_box=NS(location=NS(**dict(zip('xyz',center))),extent=NS(**dict(zip('xyz',extent)))))

@pytest.mark.parametrize('extent,center', [((-float('inf'),)*3,(float('nan'),)*3),((0,0,0),(0,0,0)),((1,1,-1),(0,0,0))])
def test_empty_mesh_rejected(extent,center):
    with pytest.raises(RuntimeError,match='scene_mesh_assignment_failed'):
        validate_mesh_actor(Blueprint(),actor(extent,center))

def test_thin_leaf_and_non_mesh_are_allowed():
    validate_mesh_actor(Blueprint(),actor((.260156,.172578,.019639)))
    validate_mesh_actor(NS(id='walker.pedestrian.0012'),NS())
    validate_mesh_actor(Blueprint(),None)
