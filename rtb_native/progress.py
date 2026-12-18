"""Report the existing read-only telemetry to a terminal; never contact CARLA."""
import json
from pathlib import Path
import time


class TerminalProgress:
    def __init__(self, output, scene):
        self.path = Path(output) / 'live_state.json'
        self.scene = scene
        self.next_update = 0.

    def update(self):
        now = time.monotonic()
        if now < self.next_update:
            return
        self.next_update = now + 2.
        try:
            live = json.loads(self.path.read_text())
        except (OSError, ValueError):
            return
        phase = live.get('phase', 'starting')
        age = max(0., time.time() - live.get('updated_at', time.time()))
        if live.get('speed_kmh') is not None:
            message = ('speed=%.2f km/h throttle=%.2f brake=%.2f steer=%.2f frame=%s'
                       % (live['speed_kmh'], live.get('throttle', 0.), live.get('brake', 0.),
                          live.get('steer', 0.), live.get('frame', '?')))
        else:
            message = 'waiting for Ego; ' + live.get('startup_detail', '')
        heartbeat=self.path.with_name('launcher_state.json')
        if age>4. and heartbeat.is_file():
            try:
                launcher=json.loads(heartbeat.read_text())
                if time.time()-launcher.get('updated_at',0)<5.:
                    message+='; worker alive, phase in progress'
            except (OSError,ValueError):pass
        print('[RTB %s] %s | %s | state_age=%.1fs' % (self.scene, phase, message, age), flush=True)


def resolve_render_mode(model, requested='auto', existing=False, windowed=False):
    if windowed and existing:
        raise ValueError('windowed requires an owned server; existing CARLA owns its window')
    if windowed:
        if requested=='no-rendering':raise ValueError('A visible window requires rendering')
        if requested not in ('auto','offscreen'):raise ValueError('Unknown rendering mode: '+str(requested))
        return 'windowed'
    if requested not in ('auto','offscreen','no-rendering'):
        raise ValueError('Unknown rendering mode: '+str(requested))
    if requested == 'auto':
        return 'no-rendering' if model == 'expert_replay' and not existing else 'offscreen'
    if requested == 'no-rendering' and model != 'expert_replay':
        raise ValueError('Camera models require rendering; use offscreen (no window)')
    if requested == 'no-rendering' and existing:
        raise ValueError('no-rendering requires an owned expert server; existing CARLA retains its rendering')
    return requested
