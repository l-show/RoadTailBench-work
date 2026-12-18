"""Header audit must not inspect or execute scenario behavior."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.audit_scene_imports import header_imports


def test_header_scan_stops_before_function_body(tmp_path):
    path = tmp_path/'scene.py'
    path.write_text('import carla\ntry:\n    import pandas as pd\nexcept ImportError:\n    pass\n'
                    'def main():\n    import missing_body_package\nraise RuntimeError("never execute")\n')
    assert header_imports(path) == [dict(module='carla', line=1), dict(module='pandas', line=3)]


def test_header_scan_handles_bom_and_legacy_invalid_prefix(tmp_path):
    path = tmp_path/'scene.py'
    path.write_text('\ufefflegacy invalid text\nimport numpy as np\nfrom pathlib import Path\n'
                    'class Scene:\n    import missing_body_package\n')
    assert header_imports(path) == [dict(module='numpy', line=2), dict(module='pathlib', line=3)]
