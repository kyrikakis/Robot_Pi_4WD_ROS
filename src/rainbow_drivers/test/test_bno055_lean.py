"""bno055_lean's IMU message against the stock driver's, from the same bytes."""

import struct
from types import SimpleNamespace

import pytest

pytest.importorskip('bno055')
pytest.importorskip('rclpy')

from rainbow_drivers.bno055_lean import decode, diagonal  # noqa: E402, I100
from rclpy.clock import Clock  # noqa: E402


def sample_buffer(quat=(16000, -3000, 2000, 1000)):
    """Build a 45-byte sensor read: accel, mag, gyro, euler, quaternion, linear acc, gravity, temp."""
    words = [123, -456, 980,  -30, 40, -50,  17, -900, 32000,  0, 0, 0,
             *quat,  -12, 345, -678,  1, 2, 981]
    return bytearray(struct.pack('<22h', *words) + bytes([31]))


def stock_imu(buf):
    """Run the stock SensorService.get_sensor_data on buf and return its /imu message."""
    from bno055.sensor.SensorService import SensorService
    published = {}

    class Pub:
        def __init__(self, topic):
            self.topic = topic

        def publish(self, msg):
            published[self.topic] = msg

    node = SimpleNamespace(create_publisher=lambda _t, topic, _q: Pub(topic),
                           create_service=lambda *a: None, get_clock=Clock)
    v = SimpleNamespace
    param = SimpleNamespace(
        ros_topic_prefix=v(value='bno055/'), frame_id=v(value='imu2_frame'),
        acc_factor=v(value=100.0), gyr_factor=v(value=900.0), mag_factor=v(value=16e6),
        grav_factor=v(value=100.0), variance_orientation=v(value=[0.1, 0.2, 0.3]),
        variance_acc=v(value=[0.4, 0.5, 0.6]), variance_angular_vel=v(value=[0.7, 0.8, 0.9]),
        variance_mag=v(value=[0.0, 0.0, 0.0]))
    con = SimpleNamespace(receive=lambda _reg, _n: buf)
    SensorService(node, con, param).get_sensor_data()
    return published['bno055/imu'], published['bno055/temp']


def test_same_imu_as_stock_driver():
    buf = sample_buffer()
    imu, temp = stock_imu(buf)
    orientation, acc, gyr, temperature = decode(buf, 100.0, 900.0)
    o, a, g = imu.orientation, imu.linear_acceleration, imu.angular_velocity
    assert orientation == pytest.approx((o.x, o.y, o.z, o.w))
    assert acc == pytest.approx((a.x, a.y, a.z))
    assert gyr == pytest.approx((g.x, g.y, g.z))
    assert temperature == temp.temperature
    assert list(imu.orientation_covariance) == diagonal([0.1, 0.2, 0.3])
    assert list(imu.linear_acceleration_covariance) == diagonal([0.4, 0.5, 0.6])
    assert list(imu.angular_velocity_covariance) == diagonal([0.7, 0.8, 0.9])


def test_zero_quaternion_is_skipped():
    assert decode(sample_buffer(quat=(0, 0, 0, 0)), 100.0, 900.0) is None
