"""Check native model imports and assets with no simulator or GPU initialization."""
import importlib
import importlib.util
import json
import os
from pathlib import Path

from rtb_native.configuration import ZOO
from rtb_native.models import load_module,audit_imports


def main():
    spec=json.loads(Path(os.environ['HQJ_AGENT_SPEC']).read_text())
    model=spec['name']
    if model=='expert_replay':
        import carla
        import numpy
        print('EXPERT_PREFLIGHT='+json.dumps(dict(status='carla_numpy_imports_ok',neural_model_loaded=False)))
        return
    module=load_module(model,spec)
    assert hasattr(module,module.get_entry_point())
    if spec.get('constructor') == 'rtb':
        for path in spec.get('required_assets',[]):
            if not Path(path).exists():raise FileNotFoundError(path)
        audit=audit_imports()
        print('NATIVE_PREFLIGHT='+json.dumps(dict(model=model,status='entry_and_declared_assets_ok',
            legacy_framework_imported=audit['legacy_framework_imported'],cuda_inference_tested=False)))
        return
    if model=='original_uniad':
        from roadtailbench_zoo.official_uniad.model_tiaoshi import OfficialUniADModel
        from mmcv import Config
        from mmdet3d.models import build_model
        actual=json.loads((ZOO/'configs/original_uniad.json').read_text())
        required=[actual[k] for k in ('official_repo','config_path','checkpoint_path','sensor_contract')]
        config=Config.fromfile(actual['config_path'])
        importlib.import_module('projects.mmdet3d_plugin')
    else:
        required=spec['agent_config'].split('+')[:2] if '+' in spec['agent_config'] else [spec['agent_config']]
        if model in ('uniad','vad_b2d','sparsedrive_v2'):
            from mmcv import Config
            config=Config.fromfile(required[0])
            plugin=config.get('plugin_dir','')
            if plugin:importlib.import_module(('Bench2DriveZoo.' if model in ('uniad','vad_b2d') else '')+plugin.replace('/','.').strip('.'))
        if model=='lmdrive':
            settings=importlib.util.spec_from_file_location('rtb_lmdrive_config',required[0])
            config=importlib.util.module_from_spec(settings);settings.loader.exec_module(config)
            values=config.GlobalConfig()
            required += [getattr(values,k) for k in ('llm_model','preception_model_ckpt','lmdrive_ckpt')]
    for path in required:
        if not Path(path).exists():raise FileNotFoundError(path)
    audit=audit_imports()
    import torch
    print('NATIVE_PREFLIGHT='+json.dumps(dict(model=model,torch=torch.__version__,status='imports_and_asset_paths_ok',
        legacy_framework_imported=audit['legacy_framework_imported'],module_count=len(audit['modules']),cuda_inference_tested=False)),flush=True)


if __name__=='__main__':main()
