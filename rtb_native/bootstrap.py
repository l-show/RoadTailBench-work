"""Start a declared isolated native worker without running environment .pth hooks."""
import json
import os
import runpy
import sys
from pathlib import Path

if not sys.flags.no_site:
    raise RuntimeError('Use python -S for RTB model workers')
paths=json.loads(os.environ['RTB_PYTHON_PATHS'])
standard=[p for p in sys.path if p and 'site-packages' not in p and 'dist-packages' not in p]
packages=[p for p in paths if 'site-packages' in p or 'dist-packages' in p]
sys.path[:]=[p for p in paths if p not in packages]+[p for p in standard if p not in paths]+packages
mode=sys.argv[1]
sys.argv=sys.argv[1:]
if mode == '--script':
    target = Path(sys.argv[1]).resolve()
    allowed = Path(__file__).resolve().parents[1] / 'tools'
    if target.parent != allowed or target.suffix != '.py':
        raise ValueError('Native helper script must be a project tools/*.py file')
    sys.argv = sys.argv[1:]
    runpy.run_path(str(target), run_name='__main__')
else:
    runpy.run_module('rtb_native.'+mode,run_name='__main__')
