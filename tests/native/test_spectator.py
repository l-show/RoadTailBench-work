"""Observer behavior with fake CARLA objects; no server or GPU required."""
import math
import sys
from types import SimpleNamespace as S

import pytest

from rtb_native.background import ScenarioWorld
from rtb_native.worker import update_spectator


def test_observer_tracks_translation_turns_and_slopes(monkeypatch):
    monkeypatch.setitem(sys.modules,'carla',S(
        Location=lambda **kw:S(**kw),Rotation=lambda **kw:S(**kw),
        Transform=lambda location,rotation:S(location=location,rotation=rotation)))
    observed=[]
    world=S(get_spectator=lambda:S(set_transform=observed.append))
    pose=S(x=0.,y=0.,z=1.,yaw=0.,pitch=0.)
    def transform():
        yaw,pitch=math.radians(pose.yaw),math.radians(pose.pitch)
        forward=S(x=math.cos(pitch)*math.cos(yaw),y=math.cos(pitch)*math.sin(yaw),z=math.sin(pitch))
        return S(location=S(x=pose.x,y=pose.y,z=pose.z),rotation=S(yaw=pose.yaw),get_forward_vector=lambda:forward)
    ego=S(is_alive=True,get_transform=transform)
    update_spectator(world,ego)
    assert vars(observed[-1].location)==pytest.approx(dict(x=-6.,y=0.,z=4.))
    pose.x,pose.y,pose.z,pose.yaw=20.,30.,5.,90.
    update_spectator(world,ego)
    assert vars(observed[-1].location)==pytest.approx(dict(x=20.,y=24.,z=8.))
    assert vars(observed[-1].rotation)==dict(pitch=-15.,yaw=90.)
    pose.pitch=30.
    update_spectator(world,ego)
    assert observed[-1].location.z==pytest.approx(5.)
    ego.is_alive=False
    update_spectator(world,ego)
    update_spectator(world,None)
    assert len(observed)==3


def test_background_cannot_replace_observer_pose():
    writes=[]
    spectator=S(set_transform=writes.append,get_transform=lambda:'current pose')
    view=ScenarioWorld(S(get_spectator=lambda:spectator),S(id=1),{},None)
    view.get_spectator().set_transform('scene camera')
    assert writes==[]
    assert view.get_spectator().get_transform()=='current pose'


@pytest.mark.parametrize('flags,expected',[((),True),(('--follow-ego',),True),(('--no-follow-ego',),False)])
def test_cli_observer_default_and_explicit_options(monkeypatch,flags,expected):
    from rtb_native import cli
    runs=[]
    monkeypatch.setattr(cli,'run_one',lambda args,scene:runs.append(args.follow_ego) or 0)
    assert cli.main(['run','--model','transfuser_garage','--scenes','RTB099',*flags])==0
    assert runs==[expected]
