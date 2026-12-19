"""Where to drive next to map more (auto map; no ROS here, the mapper node uses it).

A frontier is where known free space meets unknown space on SLAM's map. Each
frontier long enough (min_frontier_m) gets one goal: a free cell near it (within
reach_m) that

- the robot can get to through gaps at least passage_m wide: every cell on the way
  has passage_m / 2 to the nearest wall (the robot's circumscribed radius is 0.118 m:
  at 0.13 m it can turn round anywhere on the way, so it never drives into a place
  it can only leave backwards; the owner's rule, 2026-12-10: no frontiers whose
  escape routes are not bigger than the robot),
- has room to turn in place (turn_m to the nearest wall),
- is not right at the unknown (seen_m: the lidar has seen around it),
- is not near a goal tried before (avoid, avoid_m: reached, the edge stayed;
  or Nav2 failed there).

Edges whose middle is within avoid_edge_m of a point in avoid_edges are left out
altogether (the mapper's edges tried twice: unknown the lidar cannot see into from
anywhere near, under a bed, behind glass, kept it going back to one edge from ever
new spots, 2026-12-19). Each goal carries its edge's middle (cx, cy).

An edge is taken in pieces of at most segment_m square (each its own goal).

Only the edges of big unknown areas count (min_unknown_m2): small pockets inside
the mapped space (the lidar's shadow round the robot itself, under furniture) are
not worth a trip; the first runs (2026-12-10) chose goals 8-50 cm away, at such
pockets, over edges of 20-30 m. Goals closer than min_goal_m are skipped.

With no frontier goal (a new map: a small blob round a robot that has not moved
yet, its edges out of reach) summary['nudge'] is a short move instead: a spot
nudge_m away (0.5-1 m) the robot can reach and turn on, nearest the unknown, facing
the way there; None if there is none.

Walls come from the lidar (SLAM's map); low things only the ToF sees are in Nav2's
costmaps: blocked(xs, ys) -> bool array, if given, drops goal spots near them (the
mapper asks the global costmap). The goal looks at its frontier (yaw towards its middle). Goals
come best first: the longest frontier for the way there, size / (distance + 1 m),
the size counted up to segment_m.
"""

import math

import cv2
import numpy as np

OCCUPIED, FREE = 65, 25


def fill_rays(unknown, free, gap_cells=6):
    """Return (unknown, free) with unknown gaps of up to gap_cells between free cells free.

    Seen through a gap from afar, the lidar maps an area as a fan of single rays with
    unknown between them (1 deg apart: 12 cm at ~7 m): every strip between two rays
    counted as edge (4.9 m of edge in one 1.5 m piece), and no goal spot fitted in the
    fan (all within seen_m of unknown); the spots by it were tried and the robot left
    for the far side of the house (2026-12-19). Filled, the edge is the fan's far end.
    """
    k = gap_cells + 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    filled = unknown & (cv2.morphologyEx(free.astype(np.uint8), cv2.MORPH_CLOSE, kernel) > 0)
    return unknown & ~filled, free | filled


def plan(data, width, height, resolution, origin, robot, *, passage_m=0.26, turn_m=0.20,
         seen_m=0.10, min_frontier_m=0.25, reach_m=0.8, avoid=(), avoid_m=0.4,
         start_search_m=0.4, min_unknown_m2=0.5, min_goal_m=0.5, nudge_m=(0.5, 1.0),
         blocked=None, segment_m=1.5, body_m=0.06, min_region_m2=0.25, near_m=2.0,
         avoid_edges=(), avoid_edge_m=0.75):
    """Return (goals, summary).

    data: the OccupancyGrid's cells (row 0 at the origin), origin: (x, y) of cell
    (0, 0)'s corner, robot: (x, y). goals: [{'x', 'y', 'yaw', 'size_m', 'distance'}],
    best first. summary: {'frontiers': kept frontiers, 'blocked': of them, those
    with no goal (behind narrow gaps, no room to turn, or tried), 'why': '' or why
    there can be none at all}.
    """
    res = float(resolution)
    grid = np.asarray(data, dtype=np.int8).reshape(height, width)
    unknown = grid < 0
    occupied = grid >= OCCUPIED
    free = (grid >= 0) & (grid <= FREE)
    unknown, free = fill_rays(unknown, free)
    summary = {'frontiers': 0, 'blocked': 0, 'why': '', 'nudge': None, 'skipped': []}

    col = int(math.floor((robot[0] - origin[0]) / res))
    row = int(math.floor((robot[1] - origin[1]) / res))
    if not (0 <= row < height and 0 <= col < width):
        summary['why'] = 'the robot is off the map'
        return [], summary

    dist_wall = cv2.distanceTransform((~occupied).astype(np.uint8), cv2.DIST_L2, 5) * res
    dist_unknown = cv2.distanceTransform((~unknown).astype(np.uint8), cv2.DIST_L2, 5) * res
    passable = free & (dist_wall >= passage_m / 2.0)
    _, labels = cv2.connectedComponents(passable.astype(np.uint8), connectivity=8)

    start = labels[row, col]
    if start != 0:
        reach = labels == start
    else:
        reach = start_regions(labels, free, dist_wall, res, row, col, start_search_m, body_m,
                              min_region_m2)
        if reach is None:
            summary['why'] = (f'no room around the robot: it needs {passage_m * 100:.0f} cm '
                              'gaps')
            return [], summary
    goal_ok = reach & (dist_wall >= turn_m) & (dist_unknown >= seen_m)

    # only the edges of big unknown areas: small pockets are not worth a trip
    _, ulabels, ustats, _ = cv2.connectedComponentsWithStats(unknown.astype(np.uint8),
                                                             connectivity=8)
    big = ustats[:, cv2.CC_STAT_AREA] * res * res >= min_unknown_m2
    big[0] = False                      # label 0: the known cells
    cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    frontier = free & (cv2.dilate(big[ulabels].astype(np.uint8), cross) > 0)
    _, flabels = cv2.connectedComponents(frontier.astype(np.uint8), connectivity=8)
    # Long edges in pieces of at most segment_m square, each with a goal of its own: the
    # unknown's outline is often one edge round everything (17.9 m on 2026-12-10), and
    # with one goal per edge the robot was sent 8.9 m away past plenty nearby
    fr, fc = np.nonzero(flabels)
    tile = max(1, int(round(segment_m / res)))
    keys = (flabels[fr, fc].astype(np.int64) * 1_000_000 + (fr // tile) * 1000 + fc // tile)
    _, seg, counts = np.unique(keys, return_inverse=True, return_counts=True)
    seg = seg.ravel()
    seglab = np.zeros(grid.shape, dtype=np.int32)
    seglab[fr, fc] = seg + 1
    order = np.argsort(seg, kind='stable')
    ends = np.cumsum(counts)

    goals = []
    pad = int(math.ceil(reach_m / res)) + 1
    min_cells = min_frontier_m / res
    for k in range(len(counts)):
        cells = counts[k]
        if cells < min_cells:
            continue
        summary['frontiers'] += 1
        idx = order[ends[k] - cells:ends[k]]
        rr, cc = fr[idx], fc[idx]
        cx = origin[0] + (cc.mean() + 0.5) * res
        cy = origin[1] + (rr.mean() + 0.5) * res
        if any((cx - ex) ** 2 + (cy - ey) ** 2 <= avoid_edge_m ** 2 for ex, ey in avoid_edges):
            summary['blocked'] += 1
            summary['skipped'].append({'x': round(float(cx), 2), 'y': round(float(cy), 2),
                                       'size_m': round(float(cells * res), 2),
                                       'why': 'tried twice'})
            continue
        r0, r1 = max(rr.min() - pad, 0), min(rr.max() + 1 + pad, height)
        c0, c1 = max(cc.min() - pad, 0), min(cc.max() + 1 + pad, width)
        mine = seglab[r0:r1, c0:c1] == k + 1
        near = cv2.distanceTransform((~mine).astype(np.uint8), cv2.DIST_L2, 5) * res
        ok = goal_ok[r0:r1, c0:c1] & (near <= reach_m)
        rows, cols = np.nonzero(ok)
        why = ''
        if not len(rows):
            why = ('no room to turn' if (reach[r0:r1, c0:c1] & (near <= reach_m)).any()
                   else 'behind a narrow gap')
        else:
            gx = origin[0] + (cols + c0 + 0.5) * res
            gy = origin[1] + (rows + r0 + 0.5) * res
            keep = (gx - robot[0]) ** 2 + (gy - robot[1]) ** 2 >= min_goal_m ** 2
            why = '' if keep.any() else 'too close'
            for ax, ay in avoid:
                keep &= (gx - ax) ** 2 + (gy - ay) ** 2 > avoid_m ** 2
            why = why or ('' if keep.any() else 'tried')
            if blocked is not None and keep.any():
                keep &= ~blocked(gx, gy)
            why = why or ('' if keep.any() else 'costmap')
            rows, cols, gx, gy = rows[keep], cols[keep], gx[keep], gy[keep]
        if not len(rows):
            summary['blocked'] += 1
            # why each edge was left (the mapper logs the near ones on a long trip)
            summary['skipped'].append({
                'x': round(float(origin[0] + (cc.mean() + 0.5) * res), 2),
                'y': round(float(origin[1] + (rr.mean() + 0.5) * res), 2),
                'size_m': round(float(cells * res), 2), 'why': why})
            continue
        # close to the frontier first (it sees into the unknown), then near the robot
        d_robot = np.hypot(gx - robot[0], gy - robot[1])
        best = int(np.argmin(near[rows, cols] + 0.1 * d_robot))
        goals.append({'x': float(gx[best]), 'y': float(gy[best]),
                      'yaw': math.atan2(cy - gy[best], cx - gx[best]),
                      'cx': round(float(cx), 2), 'cy': round(float(cy), 2),
                      'size_m': round(float(cells * res), 2),
                      'distance': round(float(d_robot[best]), 2)})
    # a ragged edge counts many cells in its piece: at most segment_m, so between full
    # pieces the nearer wins. Goals within near_m first: finish the room it is in (it
    # drove 8.8 m across the house and back with a room ahead unfinished, 2026-12-13)
    goals.sort(key=lambda g: (g['distance'] > near_m,
                              -min(g['size_m'], segment_m) / (g['distance'] + 1.0)))
    if not goals:
        summary['nudge'] = nudge(goal_ok, dist_unknown, res, origin, robot, nudge_m, avoid,
                                 avoid_m, blocked)
    return goals, summary


def start_regions(labels, free, dist_wall, res, row, col, search_m, body_m, min_region_m2):
    """Return the passable regions (bool grid) a robot off them can start from, or None.

    The robot stands closer to a wall than passable allows (in a doorway, a small room).
    The nearest passable cell alone sometimes lay in a pocket behind furniture or in the
    room on the far side of the wall, and the edges of the room it stood in were all out
    of reach (2026-12-13). Now: every region of at least min_region_m2 with a cell within
    search_m that the robot gets to over free cells body_m from walls (it fits there),
    tiny ones only when there is nothing else.
    """
    height, width = labels.shape
    r = int(math.ceil(search_m / res))
    r0, r1, c0, c1 = max(row - r, 0), min(row + r + 1, height), max(col - r, 0), \
        min(col + r + 1, width)
    win = labels[r0:r1, c0:c1]
    if not win.any():
        return None
    yy, xx = np.mgrid[r0:r1, c0:c1]
    disc = (yy - row) ** 2 + (xx - col) ** 2 <= r * r
    fits = (free[r0:r1, c0:c1] & (dist_wall[r0:r1, c0:c1] >= body_m) & disc) | (win > 0)
    _, flood = cv2.connectedComponents(fits.astype(np.uint8), connectivity=8)
    here = flood[row - r0, col - c0]
    if here == 0:
        # the robot's own cell is tighter still: the nearest cell it fits on
        rows, cols = np.nonzero(flood)
        k = np.argmin((rows + r0 - row) ** 2 + (cols + c0 - col) ** 2)
        here = flood[rows[k], cols[k]]
    ids = np.unique(win[(flood == here) & (win > 0)])
    if not len(ids):
        k = np.argmin(np.where(win > 0, (yy - row) ** 2 + (xx - col) ** 2, np.inf))
        ids = np.array([win.flat[k]])
    areas = np.bincount(labels.ravel())[ids] * res * res
    big = ids[areas >= min_region_m2]
    return np.isin(labels, big if len(big) else ids)


def nudge(goal_ok, dist_unknown, res, origin, robot, span, avoid, avoid_m, blocked=None):
    """Return a short move {'x', 'y', 'yaw', 'distance'} towards the unknown, or None."""
    rows, cols = np.nonzero(goal_ok)
    if not len(rows):
        return None
    gx = origin[0] + (cols + 0.5) * res
    gy = origin[1] + (rows + 0.5) * res
    d = np.hypot(gx - robot[0], gy - robot[1])
    keep = (d >= span[0]) & (d <= span[1])
    for ax, ay in avoid:
        keep &= (gx - ax) ** 2 + (gy - ay) ** 2 > avoid_m ** 2
    if blocked is not None and keep.any():
        keep[keep] = ~blocked(gx[keep], gy[keep])
    if not keep.any():
        return None
    idx = np.flatnonzero(keep)
    best = idx[int(np.argmin(dist_unknown[rows[idx], cols[idx]]))]
    return {'x': float(gx[best]), 'y': float(gy[best]),
            'yaw': math.atan2(gy[best] - robot[1], gx[best] - robot[0]),
            'distance': round(float(d[best]), 2), 'size_m': 0.0}


def open_headings(data, width, height, resolution, origin, robot, *, n=8, max_m=1.0,
                  clear_m=0.08, skip_m=0.15, blocked=None):
    """Return the directions to drive a short way in, most open first: [(yaw, free_m)].

    For auto map's first move when straight ahead is blocked (2026-12-12: it started
    facing an obstacle, the move ahead failed "Collision Ahead" twice and it gave up).
    A ray from the robot in each of n directions runs until a cell that is not known
    free, has a wall within clear_m (half the robot's width and a bit; not checked in
    the first skip_m: the robot may stand close to a wall), or is blocked (the
    costmap), up to max_m.
    """
    res = float(resolution)
    grid = np.asarray(data, dtype=np.int8).reshape(height, width)
    free = (grid >= 0) & (grid <= FREE)
    occupied = grid >= OCCUPIED
    dist_wall = cv2.distanceTransform((~occupied).astype(np.uint8), cv2.DIST_L2, 5) * res
    steps = np.arange(res / 2.0, max_m + 1e-9, res / 2.0)
    out = []
    for k in range(n):
        yaw = -math.pi + 2.0 * math.pi * k / n
        xs = robot[0] + steps * math.cos(yaw)
        ys = robot[1] + steps * math.sin(yaw)
        c = np.floor((xs - origin[0]) / res).astype(int)
        r = np.floor((ys - origin[1]) / res).astype(int)
        ok = (r >= 0) & (r < height) & (c >= 0) & (c < width)
        ok[ok] = free[r[ok], c[ok]] & ((dist_wall[r[ok], c[ok]] >= clear_m)
                                       | (steps[ok] < skip_m))
        if blocked is not None:
            # not near the robot either: standing close to something, it stands in the
            # costmap's inflation, and every direction read blocked (2026-12-13)
            far = ok & (steps >= skip_m)
            if far.any():
                ok[far] = ~blocked(xs[far], ys[far])
        bad = np.flatnonzero(~ok)
        run = float(steps[bad[0]] - res / 2.0) if len(bad) else float(steps[-1])
        out.append((yaw, round(max(run, 0.0), 2)))
    out.sort(key=lambda h: -h[1])
    return out


def frontier_near(data, width, height, resolution, origin, point, radius_m, min_frontier_m=0.25,
                  min_unknown_m2=0.5):
    """Tell whether a frontier (min_frontier_m long) is still within radius_m of (x, y).

    Only at unknown areas as plan counts them (min_unknown_m2, or reaching past the
    window): small pockets kept it driving to edges already mapped (2026-12-19).
    """
    res = float(resolution)
    grid = np.asarray(data, dtype=np.int8).reshape(height, width)
    r = int(math.ceil(radius_m / res)) + 1
    col = int(math.floor((point[0] - origin[0]) / res))
    row = int(math.floor((point[1] - origin[1]) / res))
    r0, r1 = max(row - r, 0), min(row + r + 1, height)
    c0, c1 = max(col - r, 0), min(col + r + 1, width)
    if r0 >= r1 or c0 >= c1:
        return False
    win = grid[r0:r1, c0:c1]
    unknown, free = fill_rays(win < 0, (win >= 0) & (win <= FREE))
    n, ulabels, ustats, _ = cv2.connectedComponentsWithStats(unknown.astype(np.uint8),
                                                             connectivity=8)
    big = ustats[:, cv2.CC_STAT_AREA] * res * res >= min_unknown_m2
    x0, y0 = ustats[:, cv2.CC_STAT_LEFT], ustats[:, cv2.CC_STAT_TOP]
    big |= ((x0 == 0) | (y0 == 0) | (x0 + ustats[:, cv2.CC_STAT_WIDTH] >= win.shape[1])
            | (y0 + ustats[:, cv2.CC_STAT_HEIGHT] >= win.shape[0]))
    big[0] = False
    cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    frontier = free & (cv2.dilate(big[ulabels].astype(np.uint8), cross) > 0)
    rows, cols = np.nonzero(frontier)
    if not len(rows):
        return False
    close = (rows + r0 - row) ** 2 + (cols + c0 - col) ** 2 <= (radius_m / res) ** 2
    return close.sum() * res >= min_frontier_m


def costmap_blocked(data, width, height, resolution, origin, max_cost=50):
    """Return blocked(xs, ys) for plan: cells of a costmap (0-100) at max_cost or more.

    Spots off the costmap are not blocked (no data there).
    """
    grid = np.asarray(data, dtype=np.int8).reshape(height, width)
    res = float(resolution)

    def blocked(xs, ys):
        c = np.floor((np.asarray(xs) - origin[0]) / res).astype(int)
        r = np.floor((np.asarray(ys) - origin[1]) / res).astype(int)
        inside = (r >= 0) & (r < height) & (c >= 0) & (c < width)
        out = np.zeros(len(c), dtype=bool)
        out[inside] = grid[r[inside], c[inside]] >= max_cost
        return out
    return blocked
