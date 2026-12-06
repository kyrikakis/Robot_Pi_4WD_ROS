"""Text to speech with espeak-ng.

Interfaces:
  ~/say              rainbow_interfaces/srv/Say   returns once spoken
  /speech/speak      std_msgs/String              say this (kept from the old node)
  /speech/amplitude  std_msgs/UInt16              set the volume, 0-200
  /speech/speaking   std_msgs/Bool (latched)      true while speaking (the voice
                                                  node does not listen meanwhile)
  /speech/question   std_msgs/Empty               what was just said was a question:
                                                  the voice node listens for the answer
  /speech/stop       std_msgs/Empty               stop talking now ("stop" stops everything);
                                                  says already waiting are dropped too
"""

import subprocess
import threading
import time

from rainbow_interfaces.srv import Say
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty, String, UInt16


class SpeechNode(Node):

    def __init__(self):
        super().__init__('speech')
        self.voice = self.declare_parameter('voice', 'mb-us2').value
        self.speed = self.declare_parameter('speed', 120).value
        self.word_gap = self.declare_parameter('word_gap', 0.9).value
        self.device = self.declare_parameter('audio_device', 'plughw:2,0').value
        self.amplitude = self.declare_parameter('amplitude', 40).value

        self.lock = threading.Lock()
        self.process = None         # the espeak-ng speaking now
        self.stopped_at = -1e9
        # Its own thread: a stop must arrive while a say is speaking
        self.create_subscription(Empty, '/speech/stop', self.on_stop, 10,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(String, '/speech/speak', lambda m: self.speak(m.data), 10)
        self.create_subscription(UInt16, '/speech/amplitude', self.on_amplitude, 10)
        self.create_service(Say, '~/say', self.on_say)
        self.speaking_pub = self.create_publisher(
            Bool, '/speech/speaking',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.speaking_pub.publish(Bool(data=False))
        self.question_pub = self.create_publisher(Empty, '/speech/question', 10)

    def speak(self, text):
        """Speak text; returns an error message, or '' on success."""
        if time.monotonic() - self.stopped_at < 0.5:
            return 'stopped'        # sent before the stop, waiting behind the cut one
        cmd = ['espeak-ng', '-v', self.voice, '-s', str(self.speed),
               '-g', str(self.word_gap), '-d', self.device,
               '-a', str(self.amplitude), text]
        self.speaking_pub.publish(Bool(data=True))
        stopped = False
        try:
            with self.lock:
                self.process = subprocess.Popen(cmd, stdout=subprocess.DEVNULL,
                                                stderr=subprocess.PIPE)
            _, stderr = self.process.communicate(timeout=60)
            stopped = self.process.returncode < 0
            if self.process.returncode > 0:
                error = (f'espeak-ng exit {self.process.returncode} '
                         f'{stderr.decode(errors="replace").strip()}')
                self.get_logger().error(f'espeak-ng failed: {error}')
                return error
            return 'stopped' if stopped else ''
        except (subprocess.TimeoutExpired, OSError) as e:
            self.get_logger().error(f'espeak-ng failed: {e}')
            if self.process is not None:
                self.process.kill()
            return str(e)
        finally:
            with self.lock:
                self.process = None
            self.speaking_pub.publish(Bool(data=False))
            if text.rstrip().endswith('?') and not stopped:
                self.question_pub.publish(Empty())

    def on_stop(self, _msg):
        self.stopped_at = time.monotonic()
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
                self.get_logger().info('stopped talking')

    def on_amplitude(self, msg):
        self.amplitude = msg.data

    def on_say(self, request, response):
        if request.volume:
            self.amplitude = request.volume
        error = self.speak(request.text)
        response.success = not error or error == 'stopped'
        response.message = error or 'ok'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SpeechNode()
    try:
        # Two threads: says one at a time (default group), /speech/stop beside them
        rclpy.spin(node, executor=MultiThreadedExecutor(num_threads=2))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
