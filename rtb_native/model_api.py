"""Small RTB-owned API vocabulary accepted by existing external model entrypoints.

These compatibility module names are installed only in the isolated native worker.
No upstream evaluator, sensor interface, data provider or scenario runner is loaded.
"""
import datetime
import sys
import types
from enum import Enum

from rtb_native.navigation import route_samples, georeference


class Track(Enum):
    SENSORS = 'SENSORS'
    MAP = 'MAP'


class RuntimeContext:
    client = None
    world = None
    ego = None
    time = 0.
    frame = 0
    image_writer = None

    @classmethod
    def update(cls, snapshot):
        cls.frame = snapshot.frame
        cls.time = snapshot.timestamp.elapsed_seconds


class SensorMailbox:
    def __init__(self):
        self.rig = None

    def get_data(self, frame):
        if self.rig is None:
            raise RuntimeError('Sensors are not attached')
        return self.rig.read(frame)


class ModelAgent:
    def __init__(self, host=None, port=None, debug=False):
        self.track = Track.SENSORS
        self.sensor_interface = SensorMailbox()
        self.hero_actor = RuntimeContext.ego
        self._global_plan = None
        self._global_plan_world_coord = None

    def set_global_plan(self, gps, world):
        indices = route_samples(world, 50.)
        self._global_plan = [gps[i] for i in indices]
        self._global_plan_world_coord = [world[i] for i in indices]
        self._plan_gps_HACK = gps

    def __call__(self):
        data=self.sensor_interface.get_data(RuntimeContext.frame)
        writer=RuntimeContext.image_writer
        if writer is not None and writer.enabled:
            writer.write_bundle(data)
        control = self.run_step(data, RuntimeContext.time)
        control.manual_gear_shift = False
        return control

    def get_hero(self):
        self.hero_actor = RuntimeContext.ego

    def get_metric_info(self):
        ego = RuntimeContext.ego
        transform = ego.get_transform()
        def xyz(vector):
            return [vector.x, vector.y, vector.z]
        return dict(acceleration=xyz(ego.get_acceleration()), angular_velocity=xyz(ego.get_angular_velocity()),
                    forward_vector=xyz(transform.get_forward_vector()), right_vector=xyz(transform.get_right_vector()),
                    location=xyz(transform.location), rotation=[transform.rotation.roll, transform.rotation.pitch, transform.rotation.yaw])

    def destroy(self):
        pass


class ModelWorldAccess:
    @staticmethod
    def get_world():
        return RuntimeContext.world

    @staticmethod
    def get_map():
        return RuntimeContext.world.get_map()

    @staticmethod
    def get_client():
        return RuntimeContext.client

    @staticmethod
    def get_hero_actor():
        return RuntimeContext.ego

    @staticmethod
    def get_velocity(actor):
        return actor.get_velocity().length()


class ModelClock:
    @staticmethod
    def get_frame():
        return RuntimeContext.frame

    @staticmethod
    def get_time():
        return RuntimeContext.time

    @staticmethod
    def get_wallclocktime():
        return datetime.datetime.now()


def install_model_api():
    # The canonical project leaderboard package remains available for metrics.
    import leaderboard
    def module(name, attributes, package=False):
        result = types.ModuleType(name)
        result.__file__ = __file__
        if package:
            result.__path__ = []
        result.__dict__.update(attributes)
        sys.modules[name] = result
        parent, _, child = name.rpartition('.')
        if parent in sys.modules:
            setattr(sys.modules[parent], child, result)
        return result
    module('leaderboard.autoagents', {}, True)
    module('leaderboard.autoagents.autonomous_agent', dict(AutonomousAgent=ModelAgent, Track=Track))
    module('leaderboard.utils', {}, True)
    module('leaderboard.utils.route_manipulation', dict(downsample_route=route_samples, _get_latlon_ref=georeference))
    import os
    from pathlib import Path
    model = os.environ.get('RTB_NATIVE_MODEL')
    if model in ('lmdrive','sparsedrive_v2'):
        repository = 'opendilab-LMDrive' if model=='lmdrive' else 'swc-17-SparseDriveV2-bench2drive'
        team = module('team_code', {}, True)
        team.__path__ = [str(Path(__file__).resolve().parents[1]/'RoadTailBench-zoo/models'/repository/'leaderboard/team_code')]
    module('srunner', {}, True)
    module('srunner.scenariomanager', {}, True)
    module('srunner.scenariomanager.carla_data_provider', dict(CarlaDataProvider=ModelWorldAccess))
    module('srunner.scenariomanager.timer', dict(GameTime=ModelClock))
