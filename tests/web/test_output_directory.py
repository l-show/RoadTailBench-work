from pathlib import Path
from types import SimpleNamespace as S
import pytest
from tests.web.test_console import manager,make_run
from rtb_web.server import Console


def test_returns_only_result_or_completed_report_paths_without_spawning(manager,monkeypatch):
    import rtb_web.server as server
    folder=manager.outputs/'transfuser_garage/RTB085_native_test';make_run(folder)
    console=Console(manager);calls=[]
    monkeypatch.setattr(server.shutil,'which',lambda name:'/usr/bin/xdg-open')
    monkeypatch.setattr(server.subprocess,'run',lambda command,**kw:calls.append(command) or S(returncode=0))
    result=console.directory_path(dict(model='transfuser_garage',run_id=folder.name))
    assert result['path']==str(folder.resolve()) and calls==[]
    for value in ['../../tmp','/tmp','missing']:
        with pytest.raises(ValueError):console.directory_path(dict(model='transfuser_garage',run_id=value))
    with pytest.raises(ValueError):console.directory_path(dict(report_id='missing'))
