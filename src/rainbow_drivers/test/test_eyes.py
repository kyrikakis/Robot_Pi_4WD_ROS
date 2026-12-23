"""Tests for the eyes' frames: python3 -m pytest src/rainbow_drivers/test (no I2C needed)."""

import importlib
import sys
import types
from unittest import mock


def eyes_module():
    """The node's module; without ROS (the Mac), its imports stubbed for the import only."""
    try:
        return importlib.import_module('rainbow_drivers.eyes_node')
    except ImportError:
        pass
    stubs = {name: types.ModuleType(name) for name in (
        'rclpy', 'rclpy.node', 'rclpy.qos', 'std_msgs', 'std_msgs.msg',
        'rainbow_interfaces', 'rainbow_interfaces.srv')}
    stubs['rclpy.node'].Node = object
    stubs['rclpy.qos'].HistoryPolicy = object
    stubs['rclpy.qos'].QoSProfile = object
    stubs['rclpy.qos'].ReliabilityPolicy = object
    stubs['std_msgs.msg'].String = object
    stubs['rainbow_interfaces.srv'].SetExpression = object
    with mock.patch.dict(sys.modules, stubs):
        sys.modules.pop('rainbow_drivers.eyes_node', None)
        return importlib.import_module('rainbow_drivers.eyes_node')


def test_every_expression_is_8x8():
    eyes = eyes_module()
    for name, steps in eyes.EXPRESSIONS.items():
        for f, seconds in steps:
            assert len(f) == 8 and all(len(r) == 8 for r in f), name
            assert seconds is None or seconds > 0
            assert len(steps) == 1 or seconds is not None, name   # loops need times


def test_shifted():
    eyes = eyes_module()
    moved = eyes.shifted(eyes.OPEN, 2)
    assert sum(map(sum, moved)) == sum(map(sum, eyes.OPEN))   # nothing lost at +2
    assert moved[3][2 + 2] and not moved[3][0]
