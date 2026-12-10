"""Relocalization from one scan, on scans recorded on the robot (test/data).

The truth: AMCL sure at the time (amcl_sure), or the pose found and then confirmed by
AMCL after a turn (confirmed_after_turn; AMCL was lost before). The living room
(furniture hides its walls) must be rejected, never answered wrongly.
"""

import json
import math
from pathlib import Path

import pytest

from rainbow_brain.relocalize import (angle_diff, Candidate, compose, decide, inverse,
                                      is_strong, local_candidates, MapMatcher, scan_points,
                                      with_earlier_look, with_views)

HERE = Path(__file__).parent
MAP = HERE.parents[2] / 'maps' / 'home_live.yaml'
SCANS = json.loads((HERE / 'data' / 'relocalize_scans.json').read_text())['scans']

cv2 = pytest.importorskip('cv2')


@pytest.fixture(scope='module')
def matcher():
    return MapMatcher(str(MAP))


def points(scan):
    return scan_points(scan['ranges'], scan['angle_min'], scan['angle_increment'],
                       scan['range_min'], scan['range_max'])


@pytest.mark.parametrize('scan', SCANS, ids=[s['name'] for s in SCANS])
def test_recorded_scans(matcher, scan):
    r, a = points(scan)
    result = matcher.search(r, a, laser=tuple(scan['laser_in_base']))
    if scan['expected'] is None:
        assert result.status != 'found', result.best
        return
    assert result.status == 'found', [(round(c.on_walls, 2), round(c.through, 2), c.pose)
                                      for c in result.candidates[:3]]
    x, y, yaw = scan['expected']
    bx, by, byaw = result.best.pose
    assert math.hypot(bx - x, by - y) < 0.15
    assert abs(math.degrees(angle_diff(byaw, yaw))) < 10


def test_true_pose_checks_out_and_a_wrong_one_does_not(matcher):
    kitchen = next(s for s in SCANS if s['name'] == 'kitchen')
    r, a = points(kitchen)
    laser = tuple(kitchen['laser_in_base'])
    right = matcher.check(r, a, kitchen['expected'], laser)
    x, y, yaw = kitchen['expected']
    turned = matcher.check(r, a, (x, y, yaw + math.pi), laser)
    assert right.passes(0.7, 0.2)
    assert not turned.passes(0.7, 0.2)


def test_decide():
    a = Candidate(0.9, 0.05, (0.0, 0.0, 0.0))
    near = Candidate(0.85, 0.05, (0.1, 0.0, 0.1))          # the same pose, refined apart
    far = Candidate(0.8, 0.1, (3.0, 0.0, 0.0))
    reversed_ = Candidate(0.72, 0.1, (0.0, 0.0, math.pi))
    failing = Candidate(0.95, 0.4, (5.0, 5.0, 0.0))         # through walls
    assert decide([a, near])[0] == 'found'
    assert decide([a, far]) == ('ambiguous', a)
    assert decide([a, reversed_])[0] == 'found'              # 0.18 behind: clear enough
    assert decide([failing])[0] == 'none'
    assert decide([failing, a])[1] is a
    assert decide([]) == ('none', None)


def test_too_few_points(matcher):
    result = matcher.search(*scan_points([1.0] * 10, 0.0, 0.1))
    assert result.status == 'none'


def test_clear_line(matcher):
    # the passage below the bedroom: along it is clear; across the map's outer wall is not
    assert matcher.clear_line(1.70, 1.32, 1.72, 1.00)
    assert not matcher.clear_line(1.70, 1.32, -2.0, 1.32)


def test_compose_and_inverse():
    a, b = (1.0, 2.0, 0.5), (0.3, -0.2, 0.4)
    x, y, t = compose(compose(a, b), inverse(b))
    assert abs(x - 1.0) < 1e-9 and abs(y - 2.0) < 1e-9 and abs(t - 0.5) < 1e-9


def test_two_views_must_agree(matcher):
    # The same passage seen at rest and again after a turn (scans 4 and 3 are the bedroom,
    # far apart in time; here: one scan, the robot not moved): the right pose keeps its score
    # with the earlier look, a pose that fits only the current scan does not
    kitchen = next(s for s in SCANS if s['name'] == 'kitchen')
    r, a = points(kitchen)
    laser = tuple(kitchen['laser_in_base'])
    right = matcher.check(r, a, kitchen['expected'], laser)
    other = Candidate(0.9, 0.05, (4.5, 0.2, 0.5))           # fits "now" only (made up)
    both = with_earlier_look(matcher, [right, other], (r, a, laser), (0.0, 0.0, 0.0))
    assert both[0].passes(0.6, 0.25) and not both[1].passes(0.6, 0.25)


def test_strong_finds():
    best = Candidate(0.9, 0.05, (0.0, 0.0, 0.0))
    near = Candidate(0.88, 0.05, (0.1, 0.0, 0.1))           # the same pose, refined apart
    rival = Candidate(0.75, 0.1, (3.0, 0.0, 0.0))
    through = Candidate(0.85, 0.4, (5.0, 0.0, 0.0))         # through walls: no rival
    assert is_strong(best, [best, near, through])
    assert not is_strong(best, [best, rival])                # only 0.15 ahead
    assert not is_strong(Candidate(0.72, 0.18, (0, 0, 0)), [])   # the summer's room find
    assert not is_strong(None, [])


def test_later_looks_check_the_earlier_candidates_only(matcher):
    kitchen = next(s for s in SCANS if s['name'] == 'kitchen')
    r, a = points(kitchen)
    laser = tuple(kitchen['laser_in_base'])
    x, y, yaw = kitchen['expected']
    near = local_candidates(matcher, r, a, [(x + 0.1, y - 0.08, yaw + 0.1), (4.5, 0.2, 0.5)],
                            laser)
    assert math.hypot(near[0].pose[0] - x, near[0].pose[1] - y) < 0.1
    assert near[0].passes(0.7, 0.2) and not near[1].passes(0.7, 0.2)
    # every look counts, averaged: the same scan twice keeps the right pose's score
    both = with_views(matcher, near, [((r, a, laser), (0.0, 0.0, 0.0))])
    assert both[0].passes(0.7, 0.2) and both[0].pose == near[0].pose
