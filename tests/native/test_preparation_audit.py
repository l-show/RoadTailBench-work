import json
from types import SimpleNamespace as S
from rtb_native.preparation_audit import PreparationAudit
from rtb_native.initialization import DEFAULT_STABILIZATION_TICKS


def test_audit_measures_first_confirmation_interval_and_retains_collision(tmp_path):
    state={'x':0.}
    def actor(identifier,x):
        return S(id=identifier,type_id='vehicle.test',get_transform=lambda:S(
            location=S(x=x(),y=0.,z=0.),rotation=S(yaw=0.)),get_velocity=lambda:S(x=10.,y=0.,z=0.))
    ego=actor(1,lambda:state['x']);rear=actor(2,lambda:state['x']-4.)
    calls=[]
    sensor=S(listen=lambda cb:calls.append(cb),stop=lambda:calls.append('stop'),destroy=lambda:calls.append('destroy'))
    world=S(spawn_actor=lambda *a,**k:sensor,get_blueprint_library=lambda:S(find=lambda name:name),
        get_actors=lambda:S(filter=lambda pattern:[ego,rear]))
    audit=PreparationAudit(tmp_path,world,ego,S(Transform=lambda:None))
    snap=lambda frame:S(frame=frame,timestamp=S(elapsed_seconds=frame*.05))
    audit.sample(snap(10),'before_velocity_assignment')
    state['x']=.5;audit.sample(snap(11),'velocity_confirmation')
    audit.on_collision(S(frame=11,other_actor=rear,normal_impulse=S(x=1.,y=0.,z=0.)))
    state['x']=1.;audit.sample(snap(12),'background_setup')
    audit.close()
    summary=json.loads((tmp_path/'preparation_audit.json').read_text())
    assert summary['xy_path_distance_m']==1. and summary['elapsed_frames']==2
    assert summary['preparation_collision_events']==1
    collision=json.loads((tmp_path/'startup_collision_events.jsonl').read_text())
    assert collision['other_longitudinal_m']==-4.
    assert calls[-2:]==['stop','destroy']
    assert DEFAULT_STABILIZATION_TICKS==5
