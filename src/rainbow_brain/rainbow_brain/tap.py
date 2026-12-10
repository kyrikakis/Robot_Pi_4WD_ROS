"""A subscription that exists only while someone wants it, safely.

Made and destroyed at runtime on the brain's node, a subscription raced the
MultiThreadedExecutor: another of its threads was putting it in a wait set while it
was destroyed, and rclpy's InvalidHandle ("destruction was requested") killed the
brain (2026-12-10, a one-off /scan subscription while relocalizing). A Tap keeps its
subscription on a node of its own, spun by a SingleThreadedExecutor on its own
thread, and creates and destroys it only from that thread (a timer, every period_s),
so nothing else is ever waiting on it.

    tap = Tap('brain_camera', CompressedImage, topic, qos, on_raw)
    tap.want('photo', True)     # subscribed within period_s
    tap.want('photo', False)    # dropped once no user wants it

on_raw gets the serialized message on the tap's thread.
"""

import threading

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor


class Tap:

    def __init__(self, name, msg_type, topic, qos, on_raw, period_s=0.1):
        self.node = rclpy.create_node(name)
        self.msg_type, self.topic, self.qos, self.on_raw = msg_type, topic, qos, on_raw
        self.lock = threading.Lock()
        self.users = {}
        self.sub = None
        self.node.create_timer(period_s, self.reconcile)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.spin, daemon=True).start()

    def want(self, user, on):
        with self.lock:
            self.users[user] = bool(on)

    def wanted(self):
        with self.lock:
            return any(self.users.values())

    def reconcile(self):
        """On the tap's own thread: make or drop the subscription."""
        wanted = self.wanted()
        if wanted and self.sub is None:
            self.sub = self.node.create_subscription(self.msg_type, self.topic, self.on_raw,
                                                     self.qos, raw=True)
        elif not wanted and self.sub is not None:
            self.node.destroy_subscription(self.sub)
            self.sub = None

    def spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def destroy(self):
        self.executor.shutdown(timeout_sec=1.0)
        self.node.destroy_node()
