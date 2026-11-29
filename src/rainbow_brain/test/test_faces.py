"""Tests for reading the Hailo's save_face answers: python3 -m pytest src/rainbow_brain/test."""

import pytest
from rainbow_brain.faces import detection_count, save_outcome


def test_the_three_already_known_cases_share_code_1():
    assert save_outcome(1, 'Similar embedding found with the same id. Aborted, '
                           'Consider calling with append=true') == 'same'
    assert save_outcome(1, 'Similar embedding found with different id. Aborted, '
                           'Consider calling with append=true') == 'other_name'
    assert save_outcome(1, 'The id exists with distant embedding(s). Aborted, '
                           'Consider calling with append=true') == 'distant'


def test_the_other_codes():
    assert save_outcome(0, 'Person added') == 'added'
    assert save_outcome(2, 'Error: Multiple faces found') == 'many'
    assert save_outcome(3, 'Error: No faces found') == 'none'
    assert save_outcome(4, 'Failed, see the logs for more details') == 'error'


def _serialized(frame_id, n):
    pytest.importorskip('rclpy')
    from rclpy.serialization import serialize_message
    from vision_msgs.msg import Detection2D, Detection2DArray
    msg = Detection2DArray()
    msg.header.frame_id = frame_id
    msg.header.stamp.sec = 1795911331
    msg.detections = [Detection2D() for _ in range(n)]
    return serialize_message(msg)


def test_detection_count_from_bytes():
    # frame_id lengths that need 0-3 bytes of padding
    for frame_id in ('', 'a', 'ab', 'abc', 'camera_frame'):
        for n in (0, 1, 3):
            assert detection_count(_serialized(frame_id, n)) == n, (frame_id, n)


def test_detection_count_unreadable():
    assert detection_count(b'') is None
    assert detection_count(b'\x00\x01\x00\x00' + b'\x00' * 8 + b'\xff\xff\x00\x00') is None
