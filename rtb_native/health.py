"""Bounded health probes in the selected model interpreter; no simulator ticks."""
import json
from pathlib import Path
import subprocess


def write_probe(runtime, port):
    path=Path(runtime)/'health_probe.py'
    path.write_text("""import json,os,sys
paths=json.loads(os.environ['RTB_PYTHON_PATHS'])
standard=[p for p in sys.path if p and 'site-packages' not in p and 'dist-packages' not in p]
sys.path[:]=paths+standard
import carla
client=carla.Client('127.0.0.1',%d)
client.set_timeout(2.)
client.get_server_version()
""" % port)
    return path


def responsive(python, env, probe):
    try:
        result=subprocess.run([python,'-S','-B',str(probe)],env=env,
            stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=4.)
        return result.returncode==0
    except (OSError,subprocess.TimeoutExpired):return False


class HealthWindow:
    def __init__(self, threshold=3):
        self.threshold=threshold
        self.failures=0

    def update(self, healthy):
        self.failures=0 if healthy else self.failures+1
        return self.failures>=self.threshold
