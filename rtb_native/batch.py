"""Native backend for the existing RTB-owned GPU queue, without legacy launchers."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

from rtb_batch import build_plan,execute_queue,reset_for_resume,atomic_save
from rtb_resources import discover_gpus,graphics_adapters,prepare_resources,resolve_gpu,port_group
from rtb_native.configuration import ROOT,BENCH,ZOO,system_config,scene_files,model_spec,environment


def main(argv=None):
    sys.path.insert(0,str(ZOO))
    from rtb_native.configuration import EVALUATORS as LABELS
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assign',action='append',default=[])
    parser.add_argument('--gpus')
    parser.add_argument('--models')
    parser.add_argument('--scenes',default='RTB099')
    parser.add_argument('--base-port',type=int,default=11800)
    parser.add_argument('--port-step',type=int,default=100)
    parser.add_argument('--resume',type=Path)
    parser.add_argument('--fail-fast',action='store_true')
    parser.add_argument('--dry-run',action='store_true')
    parser.add_argument('--cpu-threads',type=int,default=4)
    parser.add_argument('--wall-timeout',type=int,default=2400)
    parser.add_argument('--diagnostic-ticks',type=int,default=0)
    parser.add_argument('--ego-stabilization-ticks',type=int,default=5)
    parser.add_argument('--max-speed-kmh',type=float,default=150.)
    parser.add_argument('--max-reference-distance-m',type=float,default=20.)
    parser.add_argument('--goal-tolerance-m',type=float,default=10.)
    parser.add_argument('--save-input-images',action='store_true')
    parser.add_argument('--windowed',action='store_true')
    parser.add_argument('--min-free-memory-mib',type=int,default=10240)
    parser.add_argument('--max-used-memory-mib',type=int,default=0,help='0 disables the used-VRAM ceiling')
    parser.add_argument('--min-disk-free-gib',type=float,default=10)
    args=parser.parse_args(argv)
    if not 0<=args.ego_stabilization_ticks<=200:parser.error('ego-stabilization-ticks must be 0–200')
    from rtb_native.run_limits import validate_limit
    validate_limit(args.max_speed_kmh);validate_limit(args.max_reference_distance_m)
    from rtb_native.goal import validate_goal_tolerance
    validate_goal_tolerance(args.goal_tolerance_m)
    devices=discover_gpus()
    if args.resume:
        if args.assign or args.gpus or args.models:parser.error('Resume uses saved GPU assignments')
        directory=args.resume.resolve()
        plan=json.loads((directory/'batch.json').read_text())
        if plan.get('framework')!='RoadTailBench native':raise ValueError('Not a native-framework batch')
        if args.dry_run:reset_for_resume(plan)
    else:
        directory=None
        plan=build_plan(args,devices,LABELS)
        plan['framework']='RoadTailBench native'
        plan['options']={k:getattr(args,k) for k in ('cpu_threads','wall_timeout','diagnostic_ticks',
            'min_free_memory_mib','max_used_memory_mib','min_disk_free_gib','fail_fast',
            'ego_stabilization_ticks','save_input_images','max_speed_kmh','max_reference_distance_m','goal_tolerance_m')}
        plan['options']['record_video']=False
        if args.windowed:plan['options']['windowed']=True
    if len({lane['gpu_uuid'] for lane in plan['lanes']})!=len(plan['lanes']):raise ValueError('Duplicate physical GPU lanes')
    groups=[set(port_group(lane['port'])) for lane in plan['lanes']]
    if any(a & b for i,a in enumerate(groups) for b in groups[i+1:]):raise ValueError('Overlapping saved port groups')
    selected=[resolve_gpu(lane['gpu_uuid'],devices) for lane in plan['lanes']]
    adapters=graphics_adapters(selected,system_config())
    resources=[]
    for lane in plan['lanes']:
        opts=plan['options']
        if (opts['cpu_threads']<1 or opts['wall_timeout']<1 or opts['diagnostic_ticks']<0 or
            opts['min_free_memory_mib']<0 or opts['max_used_memory_mib']<0 or opts['min_disk_free_gib']<0):raise ValueError('Invalid runtime/resource limits')
        resources.append(prepare_resources(lane['gpu_uuid'],lane['port'],system_config(),BENCH/'outputs',
            opts['min_free_memory_mib'],opts['max_used_memory_mib'],opts['min_disk_free_gib'],devices,adapters,reuse_tcp=True))
    for job in plan['jobs']:
        if job['model'] not in LABELS:raise ValueError('Unknown saved model')
        scene_files(job['scene'])
    for model in set(job['model'] for job in plan['jobs']):environment(model,model_spec(model,Path('/tmp/native_queue_check')),selected[0]['uuid'])
    print(json.dumps(dict(framework=plan['framework'],resources=resources,jobs=plan['jobs'],dry_run=args.dry_run),ensure_ascii=False,indent=2))
    if args.dry_run:return 0
    if directory is None:
        directory=BENCH/'outputs/batches'/('native_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8])
        directory.mkdir(parents=True,exist_ok=False)
        plan['created_at']=time.time()
    with (directory/'scheduler.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.resume:reset_for_resume(plan)
        print('BATCH_DIRECTORY='+str(directory),flush=True)
        return execute_queue(plan,directory,ROOT)
