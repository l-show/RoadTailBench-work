from pathlib import Path
import ast

ROOT=Path(__file__).resolve().parents[2]


def test_existing_server_branch_does_not_construct_owned_simulator():
    # Regression guard for ownership: existing simulator must never be started/stopped.
    source=(ROOT/'rtb_native/launcher.py').read_text()
    assert 'simulator=None if existing else Simulator' in source
    assert 'if simulator is not None:simulator.close()' in source
    assert "env['RTB_EXISTING_CARLA']='1' if existing else '0'" in source
    ast.parse(source)
