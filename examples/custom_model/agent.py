"""Minimal sensor/control adapter skeleton; supply a trained policy before running."""
from rtb_native.model_api import ModelAgent


def get_entry_point():
    return 'DrivingAgent'


class DrivingAgent(ModelAgent):
    def setup(self, config_path):
        # Load configuration and model weights here, in this model's environment.
        raise NotImplementedError('Implement setup() and run_step() for your trained policy')

    def sensors(self):
        return [dict(type='sensor.camera.rgb', id='front', x=1.5, y=0., z=1.7,
                     roll=0., pitch=0., yaw=0., width=800, height=600, fov=90),
                dict(type='sensor.speedometer', id='speed')]

    def run_step(self, input_data, timestamp):
        # input_data['front'] is (frame_number, BGRA uint8 array).
        # Return carla.VehicleControl(throttle=..., steer=..., brake=...).
        raise NotImplementedError('Return your policy control for these synchronized inputs')
