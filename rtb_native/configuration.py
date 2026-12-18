"""Native worker configuration: no legacy framework path on sys.path."""
import json
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT/'RoadTailBench'
ZOO = ROOT/'RoadTailBench-zoo'
MODEL_FILES={path.stem:path for path in (ROOT/'config/baselines').glob('*.json')}
for path in (ROOT/'config/models').glob('*.json'):
    if path.stem in MODEL_FILES or path.stem == 'expert_replay':
        raise ValueError('Duplicate/reserved model registration: '+path.stem)
    MODEL_FILES[path.stem]=path
LABELS={name:json.loads(path.read_text()).get('name',name) for name,path in MODEL_FILES.items()}
EVALUATORS=dict(LABELS,expert_replay='Expert scenario script')


def system_config():
    return json.loads((ROOT/'config/system.json').read_text())


def model_spec(model, output):
    if model=='expert_replay':
        return dict(name=model,conda_env='transfuser_garage_official',env={},
                    evaluation_kind='scene_ego',source='RoadTailBench/scenarios',inference_required=False)
    path=MODEL_FILES[model]
    spec=json.loads(path.read_text().replace('${WORKSPACE}',str(ROOT)))
    bridges={'uniad':'uniad_b2d_agent_hqj6sfbb.py','vad_b2d':'vad_b2d_agent_hqj6sfbb.py',
             'sparsedrive_v2':'sparsedrive_b2d_agent_hqj6sfbb.py','original_uniad':'original_uniad_agent_hqj6sfbb.py'}
    if model in bridges:spec['entry_file']=str(ZOO/'runtime'/bridges[model])
    spec['name']=model
    if model in ('uniad','vad_b2d','sparsedrive_v2'):
        fields=spec['agent_config'].split('+')[:2]+[Path(output).name]
        if model=='sparsedrive_v2':fields.append('0')
        spec['agent_config']='+'.join(fields)
    if model=='sparsedrive_v2':spec['inference_interval']=.1
    spec['env']=dict(spec.get('env',{}))
    for name in ('SAVE_PATH','ROUTES','RTB_ADS_OUTPUT_DIR'):spec['env'].pop(name,None)
    return spec


def environment(model, spec, gpu):
    system=system_config()
    prefix=Path(system['conda_root'])/'envs'/spec['conda_env']
    version=subprocess.check_output([str(prefix/'bin/python'),'-S','-B','-c',
        'import sys;print("%d.%d"%sys.version_info[:2])'],text=True).strip()
    site=prefix/'lib'/('python'+version)/'site-packages'
    paths=[ROOT,BENCH,Path(system['carla_root'])/'PythonAPI/carla']
    if spec.get('constructor') != 'rtb':
        paths[2:2]=[ZOO/'runtime',ZOO]
    paths += [Path(p) for p in spec.get('python_paths',[])]
    if model in ('uniad','vad_b2d'):
        paths += [ZOO/'models',ZOO/'models/Bench2DriveZoo',ZOO/'dependencies/b2d_torch',ZOO/'dependencies/spatial']
    elif model=='original_uniad':
        paths += [ZOO/'dependencies/uniad_evaluator',ZOO/'models/OpenDriveLab-UniAD-v2']
    elif model=='transfuser_garage':
        paths += [ZOO/'models/autonomousvision-carla_garage/team_code',ZOO/'models/autonomousvision-carla_garage']
    elif model=='sparsedrive_v2':
        repo=ZOO/'models/swc-17-SparseDriveV2-bench2drive'
        paths += [repo,repo/'leaderboard/team_code',repo/'projects/mmdet3d_plugin/ops']
    elif model=='lmdrive':
        repo=ZOO/'models/opendilab-LMDrive'
        paths += [repo,repo/'LAVIS',repo/'vision_encoder',repo/'leaderboard/team_code']
    paths += [site]+sorted(site.glob('*.egg'))
    missing=[str(p) for p in paths if not p.exists()]
    if missing:raise FileNotFoundError(missing)
    libraries=[site/'torch/lib',prefix/'lib']+sorted((site/'nvidia').glob('*/lib'))
    if model in ('uniad','vad_b2d'):libraries=[ZOO/'dependencies/b2d_torch/torch/lib',ZOO/'dependencies/spatial/lib']+libraries
    env=os.environ.copy()
    for key in ('PYTHONPATH','PYTHONHOME','LD_PRELOAD','LD_LIBRARY_PATH','CUDA_HOME','CUDA_PATH','SAVE_PATH','ROUTES'):
        env.pop(key,None)
    env.update(spec.get('env',{}))
    env.update(RTB_WORKSPACE=str(ROOT),RTB_PYTHON_PATHS=json.dumps(list(map(str,paths))),PYTHONDONTWRITEBYTECODE='1',
        PYTHONNOUSERSITE='1',PATH=str(prefix/'bin')+':/usr/local/bin:/usr/bin:/bin',
        LD_LIBRARY_PATH=':'.join(str(p) for p in libraries if p.is_dir()),CONDA_PREFIX=str(prefix),
        CONDA_DEFAULT_ENV=spec['conda_env'],CUDA_HOME=str(prefix),CUDA_PATH=str(prefix),CUDA_VISIBLE_DEVICES=str(gpu),
        IS_BENCH2DRIVE='1',HAS_DISPLAY='0',SDL_VIDEODRIVER='dummy',BNB_CUDA_VERSION='117',
        HF_HUB_OFFLINE='1',TRANSFORMERS_OFFLINE='1',OMP_NUM_THREADS='4',MKL_NUM_THREADS='4',OPENBLAS_NUM_THREADS='4')
    return str(prefix/'bin/python'),env


def scene_files(scene):
    paths={'metadata':BENCH/'metadata'/(scene+'.json'),
           'background':BENCH/'scene_ego'/(scene.rstrip('E')+'_scene_ego.py')}
    for p in paths.values():
        if not p.is_file():raise FileNotFoundError(p)
    return paths
