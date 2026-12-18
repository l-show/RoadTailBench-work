"""Wall-clock observer: reads ego state without advancing or controlling CARLA."""
import json
import math
import os
from pathlib import Path
import threading
import time


def atomic_json(path, value):
    path = Path(path)
    temporary = path.with_name(path.name + '.%s.%s.tmp' % (os.getpid(), threading.get_ident()))
    temporary.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False) + '\n')
    temporary.replace(path)


class EgoTelemetry:
    def __init__(self, out, host, port, ego_id, client_factory=None):
        self.out, self.host, self.port, self.ego_id = Path(out), host, port, ego_id
        self.phase = 'model_loading'
        self.finished = threading.Event()
        self.thread = threading.Thread(target=self.observe, daemon=True, name='rtb-ego-observer')
        self.latest = {}
        self.client_factory = client_factory

    def start(self):
        self.thread.start()

    def observe(self):
        import carla
        client = (self.client_factory or carla.Client)(self.host, self.port)
        client.set_timeout(2.)
        stationary_since = None
        last_position = None
        last_motion = time.time()
        while not self.finished.is_set():
            now = time.time()
            try:
                world = client.get_world()
                ego = world.get_actor(self.ego_id)
                if ego is None or not ego.is_alive:
                    raise RuntimeError('Ego actor is unavailable')
                tf, velocity, control = ego.get_transform(), ego.get_velocity(), ego.get_control()
                snapshot = world.get_snapshot()
                # Actor creation can precede its first replicated snapshot;
                # CARLA then exposes uninitialized transform/control values.
                if snapshot.find(self.ego_id) is None:
                    raise RuntimeError('Waiting for Ego first world snapshot')
                position = [float(tf.location.x), float(tf.location.y), float(tf.location.z)]
                speed = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
                if speed < .15:
                    stationary_since = stationary_since or now
                else:
                    stationary_since = None
                if last_position is not None and math.dist(position, last_position) >= .02:
                    last_motion = now
                last_position = position
                self.latest = dict(updated_at=now, phase=self.phase, ego_id=self.ego_id, alive=True,
                    render_mode=os.environ.get('RTB_RENDER_MODE','offscreen'),
                    frame=int(snapshot.frame), simulation_time_s=float(snapshot.timestamp.elapsed_seconds),
                    position=position, yaw_deg=float(tf.rotation.yaw), speed_kmh=float(speed*3.6),
                    throttle=float(control.throttle), brake=float(control.brake), steer=float(control.steer),
                    stationary_wall_seconds=now-stationary_since if stationary_since else 0.,
                    last_motion_at=last_motion, observer_error=None)
            except Exception as exc:
                self.latest = dict(self.latest, updated_at=now, phase=self.phase, observer_error=str(exc))
            try:
                atomic_json(self.out / 'live_state.json', self.latest)
            except OSError:
                pass
            self.finished.wait(.5)

    def close(self, status, reason):
        self.finished.set()
        self.thread.join(timeout=3.)
        atomic_json(self.out / 'live_state.json', dict(self.latest, updated_at=time.time(), phase='finished',
                                                     final_status=status, termination_reason=reason))
