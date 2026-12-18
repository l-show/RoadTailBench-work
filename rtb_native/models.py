"""Load model-side adapters unchanged behind the native RTB runtime API."""
import importlib.util
import json
import os
from pathlib import Path
import sys

from rtb_native.configuration import ZOO
from rtb_native.model_api import install_model_api


def load_module(model, registration=None):
    os.environ['RTB_NATIVE_MODEL']=model
    if registration and registration.get('constructor') == 'rtb':
        path=Path(registration['entry_file'])
    else:
        install_model_api()
        path=ZOO/'runtime'/('original_uniad_agent_hqj6sfbb.py' if model=='original_uniad' else 'native_agent_hqj6sfbb.py')
    spec=importlib.util.spec_from_file_location('rtb_native_model_entry',path)
    module=importlib.util.module_from_spec(spec)
    if registration and registration.get('constructor') == 'rtb':
        sys.modules[spec.name]=module
    spec.loader.exec_module(module)
    return module


def create_model(spec, world_plan, gps_plan, host, port):
    module=load_module(spec['name'],spec)
    native=getattr(module,'module',module)
    if hasattr(native,'SAVE_PATH'):native.SAVE_PATH=None
    agent=getattr(module,module.get_entry_point())(host,port)
    agent.set_global_plan(gps_plan,world_plan)
    agent.setup(spec.get('agent_config','') if spec.get('constructor') == 'rtb' else os.environ['HQJ_AGENT_SPEC'])
    if spec['name']=='sparsedrive_v2':
        agent.save=lambda *args,**kwargs:None
        if getattr(agent,'visualizer',None) is not None:
            agent.visualizer.image2video=lambda *args,**kwargs:None
    if spec['name']=='lmdrive':
        agent.town_id=os.environ['RTB_SCENE_ID']
        agent.scenario_cofing_name='RoadTailBench_'+os.environ['RTB_SCENE_ID']
        agent.sampled_scenarios=[]
    return agent


def capture_calibrated_inputs(agent, writer):
    if not writer.enabled:return
    original=agent.rig.get_latest_bundle
    def capture(frame,timeout):
        bundle=original(frame,timeout)
        if bundle is not None:
            writer.write_bundle({tag:(value['frame'],value['image']) for tag,value in bundle.items()})
        return bundle
    agent.rig.get_latest_bundle=capture


def audit_imports():
    modules={}
    forbidden=[]
    for name,module in list(sys.modules.items()):
        path=getattr(module,'__file__',None)
        if path:
            path=str(Path(path).resolve())
            modules[name]=path
            if 'third_party/bench2drive_runtime' in path:
                forbidden.append((name,path))
            if ('/leaderboard/leaderboard/' in path or '/scenario_runner/srunner/' in path) and '/models/' in path:
                forbidden.append((name,path))
    if forbidden:
        raise RuntimeError('Native runtime unexpectedly imported legacy evaluation code: '+repr(forbidden))
    return {'framework':'RoadTailBench native runtime','legacy_framework_imported':False,
            'model_code_is_external':True,'modules':modules}
