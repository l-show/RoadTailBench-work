import json
from pathlib import Path
from types import SimpleNamespace as S
import pytest
from rtb_native.initialization import road_speed_limit,rolling_start
from rtb_native.input_images import InputImageWriter


def test_all_metadata_have_real_road_speed_limits():
    for p in Path('RoadTailBench/metadata').glob('RTB*.json'):
        assert road_speed_limit(json.loads(p.read_text()))>0
    assert road_speed_limit({'road_speed_limit_kmh':100,'reference_speed_kmh':10})==100
    for invalid in [None,0,-1,True,float('nan'),'100']:
        with pytest.raises(ValueError):road_speed_limit({'road_speed_limit_kmh':invalid})


def test_velocity_confirmed_before_native_stabilization_and_background():
    calls=[];state={'velocity':S(x=0,y=0,z=0),'frame':0}
    def assign(v):calls.append('assign');state['velocity']=v
    ego=S(set_target_velocity=assign,get_velocity=lambda:state['velocity'],get_transform=lambda:S(
        get_forward_vector=lambda:S(x=0,y=-1,z=0),location=S(x=0,y=0,z=0)))
    def advance():
        state['frame']+=1;calls.append('tick')
        return S(frame=state['frame'],timestamp=S(elapsed_seconds=state['frame']*.05))
    result=rolling_start(ego,{'road_speed_limit_kmh':100},advance,lambda:calls.append('model'),
        lambda:calls.append('release'),5,lambda **kw:S(**kw))
    calls.append('background')
    assert calls==['release','assign','tick']+['model','tick']*5+['background']
    assert result['initial_velocity_assignments']==1
    assert result['samples'][0]['speed_kmh']==100
    assert result['rolling_ready_after_frame']==6


def test_image_capture_off_does_not_create_directory_and_on_preserves_color(tmp_path):
    import numpy as np
    from PIL import Image
    array=np.array([[[3,2,1,255]]],dtype=np.uint8)
    off=InputImageWriter(tmp_path)
    off.write('front',1,array)
    assert not (tmp_path/'input_images').exists()
    on=InputImageWriter(tmp_path,True)
    on.write('front',1,array);on.write('front',1,array)
    assert on.count==1
    assert np.abs(np.asarray(Image.open(tmp_path/'input_images/front/0000000001.jpg')).astype(int)-np.array([[[1,2,3]]])).max()<=2
    assert on.manifest()['quality']==95 and on.manifest()['chroma_subsampling']=='4:4:4'


def test_synchronous_velocity_assignment_is_used_before_confirmation():
    calls=[];velocity=S(x=10.,y=0.,z=0.)
    ego=S(get_transform=lambda:S(get_forward_vector=lambda:S(x=1.,y=0.,z=0.),location=S(x=0.,y=0.,z=0.)),
        get_velocity=lambda:velocity,set_target_velocity=lambda v:(_ for _ in ()).throw(AssertionError('Async setter')))
    snapshot=S(frame=1,timestamp=S(elapsed_seconds=.05))
    result=rolling_start(ego,{'road_speed_limit_kmh':36.},lambda:snapshot,lambda:None,lambda:None,0,
        lambda **kw:S(**kw),assign_velocity=lambda v:calls.append(v.x))
    assert calls==[10.] and result['confirmation_ticks']==1


@pytest.mark.parametrize('velocity,accepted', [
    ((24.81/3.6,0.,0.),True),  # Native physics need not retain target 30 km/h.
    ((1.,0.,0.),True),
    ((0.,0.,0.),False),
    ((0.,0.,-2.),False),  # Falling is not a rolling start.
    ((.01,0.,0.),False),  # Stationary physics jitter is not initial speed.
    ((float('nan'),0.,0.),False),
])
def test_confirmation_checks_nonstationary_start_instead_of_target_tolerance(velocity,accepted):
    ego=S(get_transform=lambda:S(get_forward_vector=lambda:S(x=1.,y=0.,z=0.),location=S(x=0.,y=0.,z=0.)),
          get_velocity=lambda:S(x=velocity[0],y=velocity[1],z=velocity[2]))
    snapshot=S(frame=1,timestamp=S(elapsed_seconds=.05))
    def start():
        return rolling_start(ego,{'road_speed_limit_kmh':30.},lambda:snapshot,lambda:None,
                             lambda:None,0,lambda **kw:S(**kw),assign_velocity=lambda v:None)
    if accepted:
        assert start()['initial_velocity_confirmation_policy']=='nonstationary_horizontal.v1'
    else:
        with pytest.raises(RuntimeError,match='did not produce horizontal motion'):start()


def test_capture_all_declared_cameras_without_history_or_input_mutation(tmp_path):
    import numpy as np
    from PIL import Image
    tags=['CAM_FRONT','CAM_FRONT_LEFT','CAM_FRONT_RIGHT','CAM_BACK','CAM_BACK_LEFT','CAM_BACK_RIGHT']
    writer=InputImageWriter(tmp_path,True)
    writer.configure([dict(id=tag,type='sensor.camera.rgb',width=40,height=24) for tag in tags])
    original=np.zeros((24,40,4),dtype=np.uint8);original[:]=[30,60,90,255]
    before=original.copy()
    for frame in range(1,5):writer.write_bundle({tag:(frame,original) for tag in tags})
    writer.write_bundle({tag:(4,original) for tag in tags})
    assert writer.count==24 and np.array_equal(original,before)
    assert len(writer.last)==6 and not writer.manifest()['missing_cameras']
    for tag in tags:
        paths=list((tmp_path/'input_images'/tag).glob('*.jpg'));assert len(paths)==4
        with Image.open(paths[0]) as saved:assert saved.size==(40,24) and saved.format=='JPEG'
    with pytest.raises(RuntimeError,match='Missing input cameras'):writer.write_bundle({tags[0]:(5,original)})


def test_calibrated_six_camera_hook_uses_same_writer(tmp_path):
    import numpy as np
    from rtb_native.models import capture_calibrated_inputs
    tags=['front','front_left','front_right','back','back_left','back_right']
    writer=InputImageWriter(tmp_path,True)
    writer.configure([dict(id=tag,type='sensor.camera.rgb') for tag in tags])
    bundle={tag:dict(frame=12,image=np.zeros((4,6,3),dtype=np.uint8)) for tag in tags}
    agent=S(rig=S(get_latest_bundle=lambda frame,timeout:bundle))
    capture_calibrated_inputs(agent,writer)
    assert agent.rig.get_latest_bundle(12,1) is bundle
    assert writer.count==6 and set(writer.manifest()['cameras'])==set(tags)
