"""Tests for reading the Hailo's save_face answers: python3 -m pytest src/rainbow_brain/test."""

import pytest
from rainbow_brain.faces import detection_count, Roster, save_outcome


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


# The roster: (track id, name, x, y, area); name '' = a face it does not know
ME = (1, '', 0.4, 0.5, 0.04)
FRIEND = (2, '', 0.8, 0.5, 0.02)


def _run(roster, start, end, faces, step=0.1):
    """Feed the same faces from start to end (s); returns everyone who joined."""
    joined = []
    t = start
    while t <= end + 1e-9:
        joined += roster.frame(t, faces)
        t += step
    return joined


def test_one_stranger_starts_an_exchange_with_them():
    r = Roster()
    _run(r, 0.0, 3.0, [ME])
    assert r.start() == (1, [], 0)
    assert r.save_target() == (1, '')


def test_two_strangers_from_the_start_the_closest_first():
    r = Roster()
    _run(r, 0.0, 3.0, [ME, FRIEND])
    assert r.start() == (1, [], 1)          # the bigger face; one other unknown in view
    assert _run(r, 3.1, 6.0, [ME, FRIEND]) == []    # already there: not "joined"
    assert r.switch() == 2                  # "the other one first"
    assert r.save_target() == (2, '')
    assert _run(r, 6.1, 8.0, [ME, FRIEND]) == []


def test_someone_joining_is_announced_once():
    r = Roster()
    _run(r, 0.0, 3.0, [ME])
    r.start()
    assert _run(r, 3.1, 3.5, [ME, FRIEND]) == []    # not yet a second in view
    assert _run(r, 3.6, 8.0, [ME, FRIEND]) == ['']
    # They look away a moment and come back with a new track id: no newcomer
    _run(r, 8.1, 9.0, [ME])
    assert _run(r, 9.1, 12.0, [ME, (7, '', 0.8, 0.5, 0.02)]) == []
    assert r.save_target() == (1, '')


def test_a_known_face_joining_is_announced_by_name():
    r = Roster()
    _run(r, 0.0, 3.0, [ME])
    r.start()
    assert _run(r, 3.1, 6.0, [ME, (5, 'Mia', 0.8, 0.5, 0.02)]) == ['Mia']


def test_the_partners_new_track_id_is_adopted():
    r = Roster()
    _run(r, 0.0, 3.0, [ME, FRIEND])
    r.start()
    _run(r, 3.1, 3.5, [FRIEND])             # my face lost a moment
    assert _run(r, 3.6, 5.0, [(9, '', 0.42, 0.5, 0.04), FRIEND]) == []
    assert r.save_target() == (9, '')


def test_the_friend_is_never_adopted_as_the_partner():
    r = Roster()
    _run(r, 0.0, 3.0, [ME, FRIEND])
    r.start()
    _run(r, 3.1, 4.0, [FRIEND])             # I walked off; the friend stays
    assert r.save_target()[0] == 1


def test_after_saving_the_next_stranger():
    r = Roster()
    _run(r, 0.0, 3.0, [ME, FRIEND])
    r.start()
    named = (1, 'Stefanos', 0.4, 0.5, 0.04)
    _run(r, 3.1, 15.0, [named, FRIEND])
    assert r.next_unknown() == 2
    assert r.save_target() == (2, '')
    assert _run(r, 15.1, 18.0, [named, FRIEND]) == []   # Stefanos is not a newcomer
    assert r.next_unknown() is None          # nobody else to meet


def test_the_exchange_ends_when_the_partner_is_gone():
    r = Roster(gone_after=5.0)
    _run(r, 0.0, 3.0, [ME])
    r.start()
    _run(r, 3.1, 9.0, [])
    assert not r.active


def test_without_an_exchange_the_largest_of_several_faces_is_saved():
    r = Roster()
    _run(r, 0.0, 1.0, [ME, FRIEND])
    assert r.save_target() == (1, '')
    r2 = Roster()
    _run(r2, 0.0, 1.0, [ME])
    assert r2.save_target() == (0, '')      # one face: the Hailo takes the only one
