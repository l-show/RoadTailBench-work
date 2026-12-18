import json
from pathlib import Path
import subprocess
import sys

from rtb_native import cli

ROOT = Path(__file__).resolve().parents[2]


def test_root_and_direct_entry_list_the_same_evaluators():
    outputs = []
    for entry in ('rtb.py', 'tools/rtb_native.py'):
        result = subprocess.run([sys.executable, '-B', str(ROOT/entry), 'models'],
                                capture_output=True, text=True, check=True)
        outputs.append(result.stdout)
    assert outputs[0] == outputs[1]
    assert len(outputs[0].splitlines()) == 7
    assert 'expert_replay' in outputs[0]


def test_root_dispatches_run_to_native_without_changing_policies(monkeypatch):
    import rtb
    calls = []
    monkeypatch.setattr(cli, 'run_one', lambda args, scene: calls.append((args, scene)) or 0)
    assert rtb.main(['run', '--model', 'uniad', '--scenes', 'RTB099,RTB085', '--dry-run']) == 0
    assert [scene for _, scene in calls] == ['RTB099', 'RTB085']
    args = calls[0][0]
    assert (args.ego_stabilization_ticks, args.max_speed_kmh,
            args.max_reference_distance_m, args.goal_tolerance_m) == (5, 150., 20., 10.)


def test_legacy_batch_is_rejected_before_launch(tmp_path, monkeypatch):
    import pytest
    from rtb_native import batch
    (tmp_path/'batch.json').write_text(json.dumps(dict(schema_version=1, jobs=[], lanes=[])))
    monkeypatch.setattr(batch, 'discover_gpus', lambda: [])
    with pytest.raises(ValueError, match='native-framework'):
        cli.main(['batch', '--resume', str(tmp_path), '--dry-run'])
