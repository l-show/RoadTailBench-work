#!/usr/bin/env python3
"""Check scene header imports in model environments without executing scenes."""
import argparse
import ast
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from rtb_native.configuration import LABELS, environment, model_spec


def header_imports(path):
    """Read only the header preceding the first definition or decorator.

    Parse import statements individually: legacy header encoding/prefix errors
    must not hide imports elsewhere in that same header.
    """
    imports = []
    with path.open(encoding='utf-8-sig') as stream:
        for number, line in enumerate(stream, 1):
            if re.match(r'^\s*(?:async\s+def\s|def\s|class\s|@)', line):
                break
            stripped = line.strip()
            if not re.match(r'^(?:import\s|from\s)', stripped):
                continue
            node = ast.parse(stripped).body[0]
            names = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module]
            imports.extend({'module': name, 'line': number} for name in names if name)
    return imports


PROBE = r'''
import importlib, importlib.metadata, json, os, sys
paths = json.loads(os.environ['RTB_PYTHON_PATHS'])
packages = [p for p in paths if 'site-packages' in p or 'dist-packages' in p]
standard = [p for p in sys.path if p and 'site-packages' not in p and 'dist-packages' not in p]
sys.path[:] = [p for p in paths if p not in packages] + standard + packages
sys.path.insert(0, os.path.join(os.environ['RTB_WORKSPACE'], 'RoadTailBench', 'scene_ego'))
results = []
for name in json.loads(os.environ['RTB_SCENE_HEADER_MODULES']):
    try:
        module = importlib.import_module(name)
        results.append(dict(module=name, ok=True, origin=getattr(module, '__file__', None)))
    except Exception as exc:
        results.append(dict(module=name, ok=False, error=type(exc).__name__ + ': ' + str(exc)))
versions = {}
for name in ('numpy', 'pandas', 'python-dateutil', 'pytz'):
    try: versions[name] = importlib.metadata.version(name)
    except importlib.metadata.PackageNotFoundError: versions[name] = None
print('RTB_HEADER_AUDIT=' + json.dumps(dict(python=sys.version.split()[0], imports=results, versions=versions)))
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='New report file; never overwrite existing reports')
    parser.add_argument('--models', nargs='+', choices=sorted(LABELS), default=sorted(LABELS))
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output already exists')
    files = {}
    for folder in ('scene_ego', 'scenarios', 'agent_ego'):
        for path in sorted((ROOT/'RoadTailBench'/folder).glob('*.py')):
            files[str(path.relative_to(ROOT))] = header_imports(path)
    modules = sorted({item['module'] for items in files.values() for item in items})
    report = dict(created_at=datetime.now(timezone.utc).isoformat(),
        scope='Header imports only, stop at first function/class/decorator; do not execute scene scripts',
        files=files, modules=modules, models={}, cuda_inference_tested=False, carla_server_connected=False)
    failed = False
    for model in args.models:
        spec = model_spec(model, Path('/tmp/rtb_header_import_audit'))
        python, env = environment(model, spec, '')
        env.update(RTB_SCENE_HEADER_MODULES=json.dumps(modules), CUDA_VISIBLE_DEVICES='', CUDA_CACHE_DISABLE='1')
        result = subprocess.run([python, '-S', '-B', '-c', PROBE], env=env, cwd=ROOT,
                                text=True, capture_output=True, timeout=90)
        records = [line for line in result.stdout.splitlines() if line.startswith('RTB_HEADER_AUDIT=')]
        if result.returncode or not records:
            data = dict(error=result.stderr[-3000:], returncode=result.returncode)
            failed = True
        else:
            data = json.loads(records[-1].split('=', 1)[1])
            failed = failed or any(not item['ok'] for item in data['imports'])
        data['conda_env'] = spec['conda_env']
        report['models'][model] = data
        failures = [item for item in data.get('imports', []) if not item['ok']]
        print(model, spec['conda_env'], 'FAIL' if failures or 'error' in data else 'OK',
              json.dumps(failures or data.get('error', ''), ensure_ascii=False), flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2)
        stream.write('\n')
    print('files=%d modules=%d report=%s' % (len(files), len(modules), args.output.resolve()))
    return int(failed)


if __name__ == '__main__':
    sys.exit(main())
