"""RTB082 startup regression: no optional dataframe dependency or hidden errors."""
import builtins
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from rtb_native.background import prepare_source
from rtb_native.launcher import collect_result_status
from rtb_native.worker import BackgroundProcess


def test_rtb082_imports_and_builds_paths_without_pandas(monkeypatch):
    original_import = builtins.__import__

    def guarded_import(name, *args, **kwargs):
        if name == 'pandas' or name.startswith('pandas.'):
            raise ModuleNotFoundError("No module named 'pandas'")
        return original_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, '__import__', guarded_import)
    monkeypatch.setitem(sys.modules, 'carla', SimpleNamespace(
        Location=lambda **kw: SimpleNamespace(**kw),
        Rotation=lambda **kw: SimpleNamespace(**kw),
        Transform=lambda location, rotation: SimpleNamespace(location=location, rotation=rotation)))
    source = ROOT / 'RoadTailBench/scene_ego/RTB082_scene_ego.py'
    namespace = {'__name__': 'rtb_native_scene'}
    exec(compile(prepare_source(source), str(source), 'exec'), namespace)
    assert namespace['RAW_ego_TRANSFORMS'][0].location.x == 211.651
    assert namespace['RAW_ego_TRANSFORMS'][-1].location.x == -8.915
    assert len(namespace['PATH_TRUCK_TRANSFORMS']) > 2
    assert len(namespace['PATH_A2_TRANSFORMS']) > 2


def test_background_eof_preserves_root_exception(tmp_path):
    process = object.__new__(BackgroundProcess)
    process.stream = io.BytesIO(b'')
    process.log_path = tmp_path / 'background.log'
    process.log_path.write_text("Traceback:\nModuleNotFoundError: No module named 'pandas'\n")
    with pytest.raises(RuntimeError, match="ModuleNotFoundError: No module named 'pandas'"):
        process.receive()


def test_missing_metrics_reports_initialization_error(tmp_path):
    detail = "Background startup failed: ModuleNotFoundError: No module named 'pandas'"
    (tmp_path / 'leaderboard_run_summary.json').write_text(json.dumps(
        {'status': 'failed', 'ticks': 0, 'error': detail}))
    record = {'returncode': 1}
    collect_result_status(tmp_path, record)
    assert record == {'returncode': 1, 'error': detail}


def test_missing_metrics_still_fails_without_summary(tmp_path):
    record = {'returncode': 0}
    collect_result_status(tmp_path, record)
    assert record['returncode'] == 1
    assert 'did not produce canonical metrics' in record['error']


def test_launcher_timeout_is_not_replaced_by_worker_error(tmp_path):
    (tmp_path / 'leaderboard_run_summary.json').write_text(json.dumps({'error': 'interrupted'}))
    record = {'returncode': 124, 'error': 'wall timeout'}
    collect_result_status(tmp_path, record)
    assert record == {'returncode': 124, 'error': 'wall timeout'}
