"""Frame-keyed CARLA sensor acquisition owned by the RTB event loop."""
from collections import OrderedDict
import math
import threading
import time


# Values preserve the currently deployed six-model sensor profile. They are
# explicit RTB experiment settings, not CARLA defaults or per-model retuning.
LIDAR_PROFILE = dict(range=85, rotation_frequency=10, channels=64, upper_fov=10, lower_fov=-30,
    points_per_second=600000, atmosphere_attenuation_rate=0.004, dropoff_general_rate=0.45,
    dropoff_intensity_limit=0.8, dropoff_zero_intensity=0.4)
IMU_PROFILE = dict(noise_accel_stddev_x=0.001, noise_accel_stddev_y=0.001, noise_accel_stddev_z=0.015,
    noise_gyro_stddev_x=0.001, noise_gyro_stddev_y=0.001, noise_gyro_stddev_z=0.001)
GNSS_PROFILE = dict(noise_alt_stddev=0.000005, noise_lat_stddev=0.000005, noise_lon_stddev=0.000005,
    noise_alt_bias=0., noise_lat_bias=0., noise_lon_bias=0.)


class FrameBuffer:
    def __init__(self, tags, capacity=32):
        if len(tags) != len(set(tags)):
            raise ValueError('Sensor IDs must be unique')
        self.tags = set(tags)
        self.capacity = capacity
        self.frames = OrderedDict()
        self.condition = threading.Condition()

    def push(self, tag, frame, value):
        with self.condition:
            if tag not in self.tags:
                raise KeyError(tag)
            self.frames.setdefault(frame, {})[tag] = (frame, value)
            while len(self.frames) > self.capacity:
                self.frames.popitem(last=False)
            self.condition.notify_all()

    def read(self, frame, timeout=30.):
        with self.condition:
            ready = self.condition.wait_for(lambda: self.tags <= self.frames.get(frame, {}).keys(), timeout)
            if not ready:
                missing = self.tags - self.frames.get(frame, {}).keys()
                raise TimeoutError('Frame %s missing sensor data: %s' % (frame, sorted(missing)))
            result = self.frames[frame]
            for number in list(self.frames):
                if number <= frame:
                    self.frames.pop(number)
            return result


def decode_sample(kind, sample):
    import numpy as np
    if kind == 'sensor.camera.rgb':
        return np.frombuffer(sample.raw_data, dtype=np.uint8).reshape(sample.height, sample.width, 4).copy()
    if kind == 'sensor.lidar.ray_cast':
        return np.frombuffer(sample.raw_data, dtype=np.float32).reshape(-1, 4).copy()
    if kind == 'sensor.other.radar':
        return np.frombuffer(sample.raw_data, dtype=np.float32).reshape(-1, 4)[:, ::-1].copy()
    if kind == 'sensor.other.gnss':
        return np.array([sample.latitude, sample.longitude, sample.altitude], dtype=np.float64)
    if kind == 'sensor.other.imu':
        a, g = sample.accelerometer, sample.gyroscope
        return np.array([a.x,a.y,a.z,g.x,g.y,g.z,sample.compass], dtype=np.float64)
    raise ValueError('Unsupported model sensor: ' + kind)


def sensor_attributes(spec):
    kind = spec['type']
    profiles = {'sensor.lidar.ray_cast': LIDAR_PROFILE, 'sensor.other.imu': IMU_PROFILE,
                'sensor.other.gnss': GNSS_PROFILE}
    result = dict(profiles.get(kind, {}))
    if kind == 'sensor.camera.rgb':
        result.update(image_size_x=spec['width'], image_size_y=spec['height'], fov=spec['fov'])
    # Old deployed profiles acquire every physics frame, even if the model
    # describes a separate inference cadence. Preserve that acquisition contract.
    return result


class SensorRig:
    def __init__(self, world, ego, specs, timeout=30.):
        import carla
        self.world, self.ego, self.specs, self.timeout = world, ego, specs, timeout
        self.buffer = FrameBuffer([s['id'] for s in specs])
        self.actors = []
        self.pseudo = []
        self.failures = []
        try:
            for spec in specs:
                kind, tag = spec['type'], spec['id']
                if kind in ('sensor.speedometer', 'sensor.opendrive_map'):
                    self.pseudo.append(spec)
                    continue
                if kind not in ('sensor.camera.rgb','sensor.lidar.ray_cast','sensor.other.gnss','sensor.other.imu','sensor.other.radar'):
                    raise ValueError('Unsupported sensor contract: ' + kind)
                blueprint = world.get_blueprint_library().find(kind)
                for key, value in sensor_attributes(spec).items():
                    blueprint.set_attribute(key, str(value))
                transform = carla.Transform(carla.Location(**{k:float(spec.get(k,0.)) for k in ('x','y','z')}),
                    carla.Rotation(**{k:float(spec.get(k,0.)) for k in ('pitch','yaw','roll')}))
                actor = world.spawn_actor(blueprint, transform, attach_to=ego)
                self.actors.append(actor)
                def callback(sample, tag=tag, kind=kind):
                    try:
                        self.buffer.push(tag, sample.frame, decode_sample(kind, sample))
                    except Exception as exc:
                        self.failures.append(str(exc))
                actor.listen(callback)
        except BaseException:
            self.close()
            raise

    def read(self, frame):
        if self.failures:
            raise RuntimeError('Sensor callback failed: ' + self.failures[0])
        for spec in self.pseudo:
            if spec['type'] == 'sensor.speedometer':
                transform, velocity = self.ego.get_transform(), self.ego.get_velocity()
                forward = transform.get_forward_vector()
                import numpy as np
                value = dict(speed=np.float64(velocity.x*forward.x + velocity.y*forward.y + velocity.z*forward.z))
            else:
                value = dict(opendrive=self.world.get_map().to_opendrive())
            self.buffer.push(spec['id'], frame, value)
        return self.buffer.read(frame, self.timeout)

    def close(self):
        from rtb_native.lifecycle import stop_and_destroy_sensors
        errors=stop_and_destroy_sensors(self.actors)
        self.actors = []
        if errors:raise RuntimeError('; '.join(errors))

    def stop(self):
        for actor in self.actors:
            actor.stop()
