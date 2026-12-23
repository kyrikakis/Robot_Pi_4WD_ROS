"""The BNO055 IMU, publishing only what is read: the stock driver, leaner.

The stock node (ros-jazzy-bno055) builds and publishes five messages per read
(imu_raw, imu, mag, grav, temp) at data_query_frequency (50 Hz), on rclpy's
default executor: ~10% of a core. Only /bno055/imu is read at that rate (EKF,
ToF levelling); the web page's System tab reads temp once every 5 s and
calib_status; imu_raw, mag and grav are not read at all.

This node runs the stock driver's setup (Bno055Node.setup: the I2C connection,
operation mode, axis remap and calibration offsets from bno055.yaml) and its
calibration status, and replaces only the periodic read: one 45-byte read, then
/bno055/imu exactly as the stock get_sensor_data builds it, and /bno055/temp at
temp_rate_hz. The stock publishers for imu_raw, mag and grav exist but stay
silent. Events executor.

Parameters: those of the stock node (bno055.yaml), plus
  temp_rate_hz   1.0
"""

from math import sqrt
import struct

from bno055 import registers
from bno055.bno055 import Bno055Node
from bno055.error_handling.exceptions import BusOverRunException
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from sensor_msgs.msg import Imu, Temperature

DATA_LENGTH = 45


def word(buf, i):
    """Signed 16-bit little-endian value at buf[i] (as the stock unpackBytesToFloat)."""
    return float(struct.unpack_from('<h', buf, i)[0])


def decode(buf, acc_factor, gyr_factor):
    """(orientation x y z w, linear acceleration, angular velocity, temperature), or None.

    The stock get_sensor_data's imu message: fused quaternion (normalized),
    linear acceleration and gyro. None when the quaternion is all zero (the
    stock node then skips the cycle on its ZeroDivisionError).
    """
    w, x, y, z = (word(buf, i) for i in (24, 26, 28, 30))
    norm = sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        return None
    orientation = (x / norm, y / norm, z / norm, w / norm)
    acc = tuple(word(buf, i) / acc_factor for i in (32, 34, 36))
    gyr = tuple(word(buf, i) / gyr_factor for i in (12, 14, 16))
    return orientation, acc, gyr, float(buf[44])


def diagonal(variance):
    return [variance[0], 0.0, 0.0, 0.0, variance[1], 0.0, 0.0, 0.0, variance[2]]


class LeanReader:
    """The periodic read and publish, on a set-up Bno055Node."""

    def __init__(self, node):
        self.node = node
        p = node.param
        self.sensor = node.sensor
        self.frame_id = p.frame_id.value
        self.acc_factor = p.acc_factor.value
        self.gyr_factor = p.gyr_factor.value
        self.orientation_cov = diagonal(p.variance_orientation.value)
        self.acc_cov = diagonal(p.variance_acc.value)
        self.gyr_cov = diagonal(p.variance_angular_vel.value)
        rate = float(p.data_query_frequency.value)
        temp_rate = node.declare_parameter('temp_rate_hz', 1.0).value
        self.temp_every = max(1, round(rate / temp_rate))
        self.count = 0
        node.create_timer(1.0 / rate, self.read)
        node.create_timer(1.0 / float(p.calib_status_frequency.value), self.calib_status)

    def read(self):
        try:
            buf = self.sensor.con.receive(registers.BNO055_ACCEL_DATA_X_LSB_ADDR, DATA_LENGTH)
        except BusOverRunException:
            return          # data not ready yet: next cycle (as the stock node)
        except Exception as e:  # noqa: B902
            self.node.get_logger().warning(f'Receiving sensor data failed with {type(e).__name__}: '
                                           f'"{e}"', throttle_duration_sec=5.0)
            return
        values = decode(buf, self.acc_factor, self.gyr_factor)
        if values is None:
            return
        orientation, acc, gyr, temperature = values
        stamp = self.node.get_clock().now().to_msg()
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        o = msg.orientation
        o.x, o.y, o.z, o.w = orientation
        msg.orientation_covariance = self.orientation_cov
        a = msg.linear_acceleration
        a.x, a.y, a.z = acc
        msg.linear_acceleration_covariance = self.acc_cov
        g = msg.angular_velocity
        g.x, g.y, g.z = gyr
        msg.angular_velocity_covariance = self.gyr_cov
        self.sensor.pub_imu.publish(msg)
        self.count += 1
        if self.count % self.temp_every == 0:
            temp = Temperature()
            temp.header.stamp = stamp
            temp.header.frame_id = self.frame_id
            temp.temperature = temperature
            self.sensor.pub_temp.publish(temp)

    def calib_status(self):
        try:
            self.sensor.get_calib_status()
        except Exception as e:  # noqa: B902
            self.node.get_logger().warning(f'Receiving calibration status failed with '
                                           f'{type(e).__name__}: "{e}"')


def main():
    rclpy.init()
    node = Bno055Node()
    try:
        node.setup()
        LeanReader(node)
        rclpy.spin(node, executor=EventsExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
