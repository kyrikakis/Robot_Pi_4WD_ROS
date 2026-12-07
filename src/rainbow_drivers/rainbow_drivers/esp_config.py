"""Sends the ESP firmware its settings on every connect.

Our firmware (firmware/) keeps the motor guards, limits, calibration and PID gains
as parameters of YB_Car_Node, with the build options as boot values; it forgets
any change at a reset. This node holds the wanted values (from
rainbow_bringup/config/esp.yaml) and sets them each time the ESP (re)connects,
seen as a new /esp_firmware message. Tuning: edit the YAML and restart
rainbow_microros, or set a value live on /YB_Car_Node (lost at the next reset).

Every parameter this node gets is passed on under the same name; integers stay
integers (guards, calibration), floats stay floats (pid_*). Sent a few at a time
(the ESP's service buffers are small); a failed call is retried every retry_s.

Parameters:
  retry_s   5.0
  (and the ESP's own: see firmware/README.md)
"""

import time

from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

OWN = ('retry_s', 'use_sim_time', 'start_type_description_service')  # this node's own
BATCH = 4


class EspConfig(Node):
    """Pushes the ESP's parameters on every connect."""

    def __init__(self):
        super().__init__('esp_config', automatically_declare_parameters_from_overrides=True)
        if not self.has_parameter('retry_s'):
            self.declare_parameter('retry_s', 5.0)
        self.retry = self.get_parameter('retry_s').value
        self.client = self.create_client(SetParameters, 'YB_Car_Node/set_parameters')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, 'esp_firmware', self.on_esp_session, latched)
        self.queue = []          # batches still to send in this session
        self.in_flight = None    # (batch, future)
        self.retry_at = 0.0
        self.sent_at = 0.0
        self.failed = []
        self.create_timer(0.5, self.tick)

    def wanted(self):
        """Return the parameters to send, as rcl_interfaces Parameter messages."""
        return [p.to_parameter_msg() for name, p in sorted(self._parameters.items())
                if name not in OWN]

    def on_esp_session(self, msg):
        """Queue everything again: a new ESP session starts from its build defaults."""
        params = self.wanted()
        self.queue = [params[i:i + BATCH] for i in range(0, len(params), BATCH)]
        self.failed = []
        self.retry_at = 0.0
        self.get_logger().info(f'ESP connected ({msg.data}); sending {len(params)} settings')

    def tick(self):
        """Send the next batch, or check the one in flight."""
        now = time.monotonic()
        if self.in_flight is not None:
            batch, future = self.in_flight
            if not future.done():
                if now - self.sent_at > 5.0:
                    self.in_flight = None          # lost: retry later
                    self.queue.insert(0, batch)
                    self.retry_at = now + self.retry
                return
            self.in_flight = None
            res = future.result()
            if res is None:
                self.queue.insert(0, batch)
                self.retry_at = now + self.retry
                return
            for p, r in zip(batch, res.results):
                if not r.successful:
                    self.failed.append(p.name)
            if not self.queue:
                if self.failed:
                    self.get_logger().warn(f'ESP refused: {", ".join(self.failed)}')
                else:
                    self.get_logger().info('ESP settings sent')
            return
        if not self.queue or now < self.retry_at:
            return
        if not self.client.service_is_ready():
            self.retry_at = now + self.retry
            return
        batch = self.queue.pop(0)
        self.sent_at = now
        self.in_flight = (batch, self.client.call_async(SetParameters.Request(parameters=batch)))


def main():
    rclpy.init()
    node = EspConfig()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
