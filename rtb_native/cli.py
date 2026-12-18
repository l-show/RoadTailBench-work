"""Unified native commands for CLI, batch and Web workers."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from rtb_native.configuration import ROOT,ZOO,environment,model_spec
from rtb_native.launcher import run_one
from rtb_batch import parse_scenes


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == 'batch':
        from rtb_native.batch import main as batch_main
        return batch_main(argv[1:])
    if argv and argv[0] in ('models', 'gpus'):
        command_parser = argparse.ArgumentParser(description=__doc__)
        command_parser.add_argument('action', choices=('models', 'gpus'))
        command_parser.parse_args(argv)
        if argv[0] == 'models':
            from rtb_native.configuration import LABELS
            for name, label in LABELS.items():
                print(name + '\t' + label)
            print('expert_replay\tExpert scenario script (separate evaluator)')
        else:
            from rtb_resources import discover_gpus
            print(json.dumps(discover_gpus(), ensure_ascii=False, indent=2))
        return 0

    sys.path.insert(0,str(ZOO))
    from rtb_native.configuration import EVALUATORS as LABELS
    parser=argparse.ArgumentParser(description=__doc__, epilog='Other commands: models, gpus, batch --help')
    parser.add_argument('action',choices=('run','check'))
    parser.add_argument('--model',choices=LABELS,required=True)
    parser.add_argument('--scenes',default='RTB099')
    parser.add_argument('--gpu',default='0')
    parser.add_argument('--port',type=int,default=11800)
    parser.add_argument('--existing-carla',action='store_true',help='Reuse a local running CARLA server; never stop its editor process')
    parser.add_argument('--windowed',action='store_true',help='Start an owned visible CARLA game; restart on the target map for each attempt')
    parser.add_argument('--render-mode',choices=('auto','offscreen','no-rendering'),default='auto',
        help='auto: owned experts use no rendering, camera models use offscreen rendering')
    view=parser.add_mutually_exclusive_group()
    view.add_argument('--follow-ego',dest='follow_ego',action='store_true',help='Follow ego from 6 m behind and 3 m above (default)')
    view.add_argument('--no-follow-ego',dest='follow_ego',action='store_false',help='Leave the CARLA spectator under manual control')
    parser.set_defaults(follow_ego=True)
    parser.add_argument('--cpu-threads',type=int,default=4)
    parser.add_argument('--wall-timeout',type=int,default=2400)
    parser.add_argument('--diagnostic-ticks',type=int,default=0)
    parser.add_argument('--ego-stabilization-ticks',type=int,default=5,help='Native model control frames before background startup (0–200)')
    parser.add_argument('--max-speed-kmh',type=float,default=150.,help='Algorithm fails above this 3D speed; 0 disables')
    parser.add_argument('--max-reference-distance-m',type=float,default=20.,help='Algorithm fails beyond nearest reference XY segment; 0 disables')
    parser.add_argument('--goal-tolerance-m',type=float,default=10.,help='Arrival within this XY distance to configured task endpoint, in meters; must be > 0 (default 10)')
    parser.add_argument('--save-input-images',action='store_true',help='Save all declared input RGB cameras as native-resolution JPEG; disabled by default')
    parser.add_argument('--min-free-memory-mib',type=int,default=10240,help='Required free VRAM at startup; default 10 GiB')
    parser.add_argument('--max-used-memory-mib',type=int,default=0,help='Maximum existing VRAM usage at startup; 0 disables (default)')
    parser.add_argument('--min-disk-free-gib',type=float,default=10)
    parser.add_argument('--dry-run',action='store_true')
    parser.add_argument('--output-root',type=Path,help='Separate result root (e.g. debug_outputs); model subdirectories are preserved')
    parser.add_argument('--result-report',type=Path,help=argparse.SUPPRESS)
    parser.add_argument('--preflight-run',action='store_true',help=argparse.SUPPRESS)
    args=parser.parse_args(argv)
    from rtb_native.run_limits import validate_limit
    from rtb_native.goal import validate_goal_tolerance
    try:
        validate_limit(args.max_speed_kmh);validate_limit(args.max_reference_distance_m)
        validate_goal_tolerance(args.goal_tolerance_m)
    except ValueError as exc:parser.error(str(exc))
    if args.windowed and args.existing_carla:parser.error('--windowed and --existing-carla are mutually exclusive')
    if not 0<=args.ego_stabilization_ticks<=200:parser.error('ego-stabilization-ticks must be 0–200')
    if (args.cpu_threads<1 or args.wall_timeout<1 or args.diagnostic_ticks<0 or args.min_free_memory_mib<0 or
        args.max_used_memory_mib<0 or args.min_disk_free_gib<0):parser.error('Invalid runtime/resource limits')
    if args.action=='check':
        with tempfile.TemporaryDirectory(prefix='rtb_native_check_') as folder:
            spec=model_spec(args.model,Path(folder))
            path=Path(folder)/'agent_spec.json';path.write_text(json.dumps(spec))
            python,env=environment(args.model,spec,'')
            env.update(HQJ_AGENT_SPEC=str(path),CUDA_VISIBLE_DEVICES='',CUDA_CACHE_DISABLE='1',
                MPLCONFIGDIR='/tmp/rtb-matplotlib-'+str(os.getuid()))
            return subprocess.call([python,'-S','-B',str(ROOT/'rtb_native/bootstrap.py'),'preflight'],env=env,cwd=ROOT)
    for scene in parse_scenes(args.scenes):
        if args.preflight_run and not args.dry_run:
            args.dry_run=True
            try:run_one(args,scene)
            finally:args.dry_run=False
        code=run_one(args,scene)
        if code:return code
    return 0


def entrypoint(argv=None):
    """Identical error and signal handling for all executable entry points."""
    import signal
    def interrupt(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, interrupt)
    try:
        code = main(argv)
    except KeyboardInterrupt:
        code = 130
    except (OSError, ValueError, RuntimeError) as exc:
        print('RTB_NATIVE_ERROR: ' + str(exc), file=sys.stderr, flush=True)
        code = 1
    raise SystemExit(code)
