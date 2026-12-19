"""Tests for auto map's frontier goals (no ROS needed; needs cv2):
python3 -m pytest src/rainbow_brain/test."""

import math

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')
from rainbow_brain.frontiers import (  # noqa: E402
    costmap_blocked, frontier_near, open_headings, plan)

RES = 0.02


def room(gap_m, size=260, corridor=30):
    """A 2.4 m room (walls 100), known free inside, unknown outside; a doorway of gap_m
    in its east wall, with corridor cells (0.6 m) of known corridor beyond it."""
    g = np.full((size, size), -1, dtype=np.int8)
    lo, hi = 40, 160                      # 0.8 .. 3.2 m
    g[lo:hi + 1, lo:hi + 1] = 100
    g[lo + 1:hi, lo + 1:hi] = 0
    if gap_m:
        half = int(round(gap_m / RES / 2))
        mid = (lo + hi) // 2
        g[mid - half:mid + half, hi] = 0               # the doorway
        g[mid - half - 1, hi:hi + corridor] = 100            # corridor walls
        g[mid + half, hi:hi + corridor] = 100
        g[mid - half:mid + half, hi:hi + corridor] = 0       # the corridor, unknown beyond
    return g


def run(g, robot=(2.0, 2.0), **kw):
    h, w = g.shape
    return plan(g.ravel(), w, h, RES, (0.0, 0.0), robot, **kw)


def test_wide_doorway_gets_a_goal_towards_the_unknown():
    goals, summary = run(room(0.5))
    assert summary['frontiers'] == 1 and len(goals) == 1
    g = goals[0]
    assert 3.1 < g['x'] < 3.85 and abs(g['y'] - 2.0) < 0.15
    assert abs(math.atan2(math.sin(g['yaw']), math.cos(g['yaw']))) < 0.3   # facing east
    assert g['distance'] == pytest.approx(math.hypot(g['x'] - 2.0, g['y'] - 2.0), abs=0.01)


def test_gap_narrower_than_the_passage_is_left_alone():
    # seen through the gap from the room when near enough; beyond reach_m, not at all
    near, _ = run(room(0.22), min_frontier_m=0.2)
    assert len(near) == 1 and near[0]['x'] < 3.2
    goals, summary = run(room(0.22, corridor=60), min_frontier_m=0.2)
    assert goals == [] and summary['frontiers'] == 1 and summary['blocked'] == 1


def test_closed_room_has_nothing_left():
    goals, summary = run(room(0))
    assert goals == [] and summary['frontiers'] == 0 and summary['blocked'] == 0


def test_tried_goals_are_avoided():
    first, _ = run(room(0.5))
    goals, summary = run(room(0.5), avoid=[(first[0]['x'], first[0]['y'])], avoid_m=1.0)
    assert goals == [] and summary['blocked'] == 1


def test_robot_near_a_wall_starts_from_the_nearest_room():
    goals, _ = run(room(0.5), robot=(0.86, 2.0))   # 4 cm from the west wall
    assert len(goals) == 1


def test_robot_off_the_map():
    goals, summary = run(room(0.5), robot=(9.0, 9.0))
    assert goals == [] and 'off the map' in summary['why']


def test_unknown_pockets_are_ignored():
    g = room(0)
    g[100, 100] = -1                       # one unknown cell in the middle of the room
    g[60:90, 60:90] = -1                   # a 0.6 x 0.6 m pocket (under a bed): 0.36 m2
    g[97:104, 97:104] = -1                 # the lidar's shadow round the robot
    goals, summary = run(g)
    assert goals == [] and summary['frontiers'] == 0


def test_long_edge_further_away_beats_a_short_one_nearby():
    g = room(0)
    g[95:110, 40] = 0                      # a 0.3 m opening in the west wall, near
    g[160, 45:155] = 0                     # a 2.2 m opening in the north wall, further
    goals, _ = run(g, robot=(1.3, 2.0), segment_m=10.0)    # edges whole
    assert len(goals) == 2
    assert goals[0]['y'] > 2.5 and goals[0]['distance'] > goals[1]['distance']


def test_no_goal_right_where_the_robot_is():
    goals, _ = run(room(0.5), robot=(3.4, 2.0))   # in the doorway's corridor
    assert all(g['distance'] >= 0.5 for g in goals)


def test_frontier_near():
    g = room(0.5)
    h, w = g.shape
    assert frontier_near(g.ravel(), w, h, RES, (0.0, 0.0), (3.6, 2.0), 0.5)
    assert not frontier_near(g.ravel(), w, h, RES, (0.0, 0.0), (1.5, 2.0), 0.5)


def test_nudge_when_nothing_is_in_reach():
    # a new map: a known blob of 1.2 m round the robot, unknown beyond, no walls
    g = np.full((200, 200), -1, dtype=np.int8)
    g[70:130, 70:130] = 0
    g[70:130, 95:100] = 100                # a wall through it, west of the robot
    goals, summary = run(g, robot=(2.2, 2.0), reach_m=0.2, min_frontier_m=5.0)
    assert goals == []
    n = summary['nudge']
    assert n is not None and 0.5 <= n['distance'] <= 1.0
    assert n['x'] > 2.0                    # not through the wall
    assert abs(math.atan2(n['y'] - 2.0, n['x'] - 2.2) - n['yaw']) < 1e-6


def test_no_nudge_with_goals():
    goals, summary = run(room(0.5))
    assert goals and summary['nudge'] is None


def test_costmap_obstacles_move_the_goal():
    first, _ = run(room(0.5))
    g = first[0]
    # a ToF obstacle on the costmap right at that goal (5 cm cells, origin 1 m)
    cost = np.zeros((60, 60), dtype=np.int8)
    c, r = int((g['x'] - 1.0) / 0.05), int((g['y'] - 1.0) / 0.05)
    cost[r - 3:r + 4, c - 3:c + 4] = 100
    blocked = costmap_blocked(cost.ravel(), 60, 60, 0.05, (1.0, 1.0))
    assert blocked(np.array([g['x'], 9.0]), np.array([g['y'], 9.0])).tolist() == [True, False]
    goals, _ = run(room(0.5), blocked=blocked)
    assert goals and math.hypot(goals[0]['x'] - g['x'], goals[0]['y'] - g['y']) > 0.1


def test_a_long_edge_comes_in_pieces_and_the_near_one_wins():
    g = room(0)
    g[160, 41:160] = 0                     # the whole north wall open: one 2.4 m edge
    whole, _ = run(g, robot=(1.0, 2.8), segment_m=10.0)
    goals, summary = run(g, robot=(1.0, 2.8), segment_m=0.6)
    assert len(whole) == 1 and summary['frontiers'] >= 3 and len(goals) >= 3
    assert goals[0]['distance'] == min(x['distance'] for x in goals)


def headings(g, robot, **kw):
    h, w = g.shape
    return open_headings(g.ravel(), w, h, RES, (0.0, 0.0), robot, **kw)


def test_open_headings_away_from_the_wall_in_front():
    # nose 6 cm from the room's east wall (x 3.2 m): best is west, east is shut
    out = headings(room(0), (3.12, 2.0))
    best_yaw, best_m = out[0]
    assert abs(abs(best_yaw) - math.pi) < 1e-6 and best_m >= 0.99
    east = {round(y, 3): m for y, m in out}[0.0]
    assert east < 0.1


def test_open_headings_stop_at_the_unknown_and_the_costmap():
    g = room(0)
    g[90:110, 120:140] = -1                 # unknown 0.4 m east of the robot at (2.0, 2.0)
    east = {round(y, 3): m for y, m in headings(g, (2.0, 2.0))}[0.0]
    assert 0.35 <= east <= 0.41
    # a costmap obstacle 0.3 m north
    cost = np.zeros((60, 60), dtype=np.int8)
    cost[26:28, 18:22] = 100                # x 1.9-2.1, y 2.3-2.4 at 5 cm from (1, 1)
    blocked = costmap_blocked(cost.ravel(), 60, 60, 0.05, (1.0, 1.0))
    north_yaw = round(-math.pi + 6 * math.pi / 4, 3)
    out = headings(room(0), (2.0, 2.0), blocked=blocked)
    north = {round(y, 3): m for y, m in out}[north_yaw]
    assert 0.25 <= north <= 0.31


def test_squeezed_robot_starts_from_its_own_room_not_a_pocket():
    # a 0.4 x 0.4 m pocket behind a 20 cm gap in the room's west wall; the robot stands
    # 4 cm from that wall, nearer to the pocket's middle than to the room's passable cells
    g = room(0.5)
    g[95:115, 20:40] = 0                    # the pocket, x 0.4-0.8
    g[94, 20:40] = g[115, 20:40] = 100
    g[95:115, 19] = 100
    g[100:110, 40] = 0                      # a 20 cm gap into it
    goals, summary = run(g, robot=(0.86, 2.08))
    assert summary['why'] == '' and len(goals) == 1 and goals[0]['x'] > 3.0


def test_near_goals_come_before_far_ones():
    g = room(0)
    g[95:100, 40] = 0                       # 0.1 m opening, west wall near the robot
    g[95:110, 40] = 0                       # (0.3 m)
    g[160, 45:155] = 0                      # 2.2 m north, further
    goals, _ = run(g, robot=(1.3, 2.0), segment_m=10.0, near_m=0.6)
    assert goals[0]['distance'] <= 0.6 < goals[1]['distance']


def test_open_headings_from_inside_the_costmap_inflation():
    def everywhere_near(xs, ys):            # blocked within 0.12 m of the robot at (2, 2)
        return np.hypot(np.asarray(xs) - 2.0, np.asarray(ys) - 2.0) < 0.12
    out = headings(room(0), (2.0, 2.0), blocked=everywhere_near)
    assert min(m for _, m in out) >= 0.99


def test_skipped_edges_say_why():
    _, summary = run(room(0.5), avoid=[(3.3, 2.0)], avoid_m=2.0)
    assert summary['skipped'] and summary['skipped'][0]['why'] == 'tried'
    _, summary = run(room(0.22, corridor=60), min_frontier_m=0.2)
    assert summary['skipped'][0]['why'] == 'behind a narrow gap'


def test_edges_tried_twice_are_left():
    goals, _ = run(room(0.5))
    g = goals[0]
    assert 'cx' in g and 'cy' in g
    again, summary = run(room(0.5), avoid_edges=[(g['cx'] + 0.3, g['cy'])])
    assert again == [] and summary['skipped'][0]['why'] == 'tried twice'


def test_frontier_near_ignores_small_pockets():
    g = np.zeros((100, 100), dtype=np.int8)
    g[48:52, 48:52] = -1                  # an 8 cm pocket in mapped floor
    h, w = g.shape
    assert not frontier_near(g.ravel(), w, h, RES, (0.0, 0.0), (1.0, 1.0), 0.6)
    g[:, 60:] = -1                        # a big unknown area past x 1.2 m
    assert frontier_near(g.ravel(), w, h, RES, (0.0, 0.0), (1.0, 1.0), 0.6)


def test_a_fan_of_rays_is_explored_to_its_far_end():
    g = np.full((150, 200), -1, dtype=np.int8)
    g[50:99, 10:60] = 0                  # mapped floor round the robot, walled in
    g[50:99:3, 60:140] = 0               # beyond: single rays 6 cm apart, unknown between
    g[49, 9:141] = g[99, 9:141] = 100
    g[49:100, 9] = 100
    goals, summary = run(g, robot=(0.6, 1.5))
    assert summary['frontiers'] <= 2     # the fan's far end (2.8 m; two pieces), not every ray
    assert goals and all(g['x'] > 2.0 for g in goals)
