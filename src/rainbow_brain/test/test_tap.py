"""Tests for Tap, the on-demand subscription (needs rclpy; skipped without it)."""

import os
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from rainbow_brain.tap import Tap  # noqa: E402
from std_msgs.msg import String  # noqa: E402


@pytest.fixture
def ros():
    os.environ.setdefault('ROS_DOMAIN_ID', '77')     # never the robot's (20)
    rclpy.init()
    yield
    rclpy.try_shutdown()


def wait(cond, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not cond() and time.monotonic() < deadline:
        time.sleep(0.05)
    return cond()


def test_subscribes_only_while_wanted(ros):
    got = []
    tap = Tap('test_tap', String, '/tap_test', 10, got.append, period_s=0.05)
    pub_node = rclpy.create_node('tap_test_pub')
    pub = pub_node.create_publisher(String, '/tap_test', 10)
    try:
        time.sleep(0.3)
        assert tap.sub is None
        tap.want('a', True)
        tap.want('b', True)
        assert wait(lambda: tap.sub is not None)
        assert wait(lambda: (pub.publish(String(data='x')), bool(got))[1])
        assert isinstance(got[0], bytes)            # serialized
        tap.want('a', False)
        time.sleep(0.3)
        assert tap.sub is not None                  # b still wants it
        tap.want('b', False)
        assert wait(lambda: tap.sub is None)
    finally:
        pub_node.destroy_node()
        tap.destroy()
