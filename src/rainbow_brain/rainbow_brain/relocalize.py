"""Find the robot on the map from one lidar scan (docs/brain.md "Relocalization").

AMCL tracks a pose it roughly knows; lost, it spreads at most max_particles guesses
over the house, updates only while the robot moves, and its forgiving laser model
lets a wrong room look "sure". This searches every pose of the map at once instead
(10 cm x 5 deg, ~0.3 million), like looking at the scan and the map side by side,
then refines the best ones and scores each two ways:

- on walls: how well the scan's points land on the map's walls (likelihood field,
  0-1; furniture the map lacks just scores nothing);
- through walls: the share of rays that pass through a real wall before their end,
  which is impossible at the true pose. Real walls are the map's occupied cells
  without small blobs (chair and table legs, which the lidar sees between).

A pose is accepted when on walls >= min_on_walls, through walls <= max_through, and
no other pose that passes (a different spot or heading) is within margin of it;
otherwise the answer is "ambiguous" or "none". Recorded on the robot (2026-12-10,
test/data/relocalize_scans.json): right poses 0.72-0.95 on walls and 3-20 % through,
wrong ones 0.30-0.68 and 10-68 %; a furnished room (the living room) passes nothing.
"""

from dataclasses import dataclass
import math
import os

import numpy as np
import yaml


@dataclass
class Candidate:
    on_walls: float
    through: float
    pose: tuple           # base pose (x, y, yaw) in the map

    def passes(self, min_on_walls, max_through):
        return self.on_walls >= min_on_walls and self.through <= max_through


@dataclass
class Result:
    status: str           # 'found', 'ambiguous' or 'none'
    best: Candidate = None
    candidates: list = None
    seconds: float = 0.0


def scan_points(ranges, angle_min, angle_increment, range_min=0.12, range_max=8.0):
    """(ranges, angles) of a scan's valid returns, as numpy arrays."""
    r = np.array([np.nan if v is None else v for v in ranges], dtype=float)
    a = angle_min + np.arange(len(r)) * angle_increment
    ok = np.isfinite(r) & (r > max(range_min, 0.05)) & (r < min(range_max, 7.9))
    return r[ok], a[ok]


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class MapMatcher:

    def __init__(self, map_yaml, sigma=0.05, min_wall_cells=50, clearance=0.08):
        import cv2
        with open(map_yaml) as f:
            meta = yaml.safe_load(f)
        image = meta['image']
        if not os.path.isabs(image):
            image = os.path.join(os.path.dirname(map_yaml), image)
        pixels = cv2.imread(image, cv2.IMREAD_GRAYSCALE)
        if pixels is None:
            raise OSError(f'cannot read the map image {image}')
        p = pixels / 255.0 if meta.get('negate', 0) else (255.0 - pixels) / 255.0
        self.occupied = p > meta.get('occupied_thresh', 0.65)
        self.free = p < meta.get('free_thresh', 0.196)
        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        self.h, self.w = pixels.shape
        self.sigma = sigma
        # Metres to the nearest occupied cell
        self.dist = cv2.distanceTransform((~self.occupied).astype(np.uint8), cv2.DIST_L2, 5)
        self.dist = self.dist * self.res
        # The on-walls score of a point in each cell (likelihood field), worked out once
        self.field = np.exp(-self.dist ** 2 / (2.0 * sigma ** 2)).astype(np.float32)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(
            self.occupied.astype(np.uint8), connectivity=8)
        keep = stats[:, cv2.CC_STAT_AREA] >= min_wall_cells
        keep[0] = False
        self.walls = keep[labels]
        # Where the robot's centre can be: free and clear of walls
        self.standable = self.free & (self.dist >= clearance)

    def cells(self, x, y):
        """(rows, cols, inside) of map coordinates."""
        c = np.floor((x - self.ox) / self.res).astype(int)
        r = self.h - 1 - np.floor((y - self.oy) / self.res).astype(int)
        inside = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        return np.clip(r, 0, self.h - 1), np.clip(c, 0, self.w - 1), inside

    def fit(self, r, a, X, Y, T, laser=(0.0, 0.0, 0.0), chunk=2000):
        """On-walls score (0-1) of the scan for each base pose; 0 where it cannot stand."""
        lx0, ly0, lt = laser
        out = np.zeros(len(X))
        for k in range(0, len(X), chunk):
            x, y, t = X[k:k + chunk, None], Y[k:k + chunk, None], T[k:k + chunk, None]
            lx = x + np.cos(t) * lx0 - np.sin(t) * ly0
            ly = y + np.sin(t) * lx0 + np.cos(t) * ly0
            px = lx + r[None] * np.cos(t + lt + a[None])
            py = ly + r[None] * np.sin(t + lt + a[None])
            rows, cols, inside = self.cells(px, py)
            s = np.where(inside, self.field[rows, cols], 0.0).mean(1)
            br, bc, binside = self.cells(X[k:k + chunk], Y[k:k + chunk])
            s[~(binside & self.standable[br, bc])] = 0.0
            out[k:k + chunk] = s
        return out

    def through_walls(self, r, a, pose, laser=(0.0, 0.0, 0.0), step=0.02, depth=0.04,
                      margin=0.10):
        """Share of rays that go at least depth into a real wall before their end."""
        x, y, t = pose
        lx = x + math.cos(t) * laser[0] - math.sin(t) * laser[1]
        ly = y + math.sin(t) * laser[0] + math.cos(t) * laser[1]
        s = np.arange(0.05, 8.0, step)[None]
        before_end = s < (r[:, None] - margin)
        px = lx + s * np.cos(t + laser[2] + a[:, None])
        py = ly + s * np.sin(t + laser[2] + a[:, None])
        rows, cols, inside = self.cells(px, py)
        hit = before_end & inside & self.walls[rows, cols]
        return float((hit.sum(1) * step >= depth).mean()) if len(r) else 1.0

    def clear_line(self, x0, y0, x1, y1, step=0.02):
        """True if no real wall lies on the straight line between two map points."""
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step) + 1)
        xs, ys = np.linspace(x0, x1, n), np.linspace(y0, y1, n)
        rows, cols, inside = self.cells(xs, ys)
        return not bool((inside & self.walls[rows, cols]).any())

    def check(self, r, a, pose, laser=(0.0, 0.0, 0.0), span=0.0, aspan=0.0):
        """Candidate for one pose, or the best within span (m) and aspan (rad) of it."""
        if span > 0.0 or aspan > 0.0:
            s, pose = self.refine(r, a, pose, laser, span=span, step=0.02, aspan=aspan,
                                  astep=math.radians(1))
        else:
            x, y, t = pose
            s = float(self.fit(r, a, np.array([x]), np.array([y]), np.array([t]), laser)[0])
        return Candidate(float(s), self.through_walls(r, a, pose, laser), tuple(pose))

    def coarse(self, r, a, xs, ys, headings, laser=(0.0, 0.0, 0.0)):
        """On-walls scores [position, heading] for many positions: per heading the scan's
        offsets are worked out once and shifted to every position (cell units)."""
        lx0, ly0, lt = laser
        cx = ((xs - self.ox) / self.res).astype(np.float32)[:, None]
        cy = ((ys - self.oy) / self.res).astype(np.float32)[:, None]
        out = np.zeros((len(xs), len(headings)), dtype=np.float32)
        for h, t in enumerate(headings):
            dx = (math.cos(t) * lx0 - math.sin(t) * ly0 + r * np.cos(t + lt + a)) / self.res
            dy = (math.sin(t) * lx0 + math.cos(t) * ly0 + r * np.sin(t + lt + a)) / self.res
            cols = np.floor(cx + dx.astype(np.float32)[None]).astype(np.int32)
            rows = self.h - 1 - np.floor(cy + dy.astype(np.float32)[None]).astype(np.int32)
            inside = (cols >= 0) & (cols < self.w) & (rows >= 0) & (rows < self.h)
            v = self.field[np.clip(rows, 0, self.h - 1), np.clip(cols, 0, self.w - 1)]
            out[:, h] = np.where(inside, v, 0.0).mean(1)
        return out

    def refine(self, r, a, pose, laser=(0.0, 0.0, 0.0), span=0.15, step=0.03,
               aspan=math.radians(6), astep=math.radians(1)):
        x, y, t = pose
        xs = np.arange(x - span, x + span + 1e-9, step)
        ys = np.arange(y - span, y + span + 1e-9, step)
        ts = np.arange(t - aspan, t + aspan + 1e-9, astep)
        X, Y, T = (v.ravel() for v in np.meshgrid(xs, ys, ts, indexing='ij'))
        s = self.fit(r, a, X, Y, T, laser)
        i = int(np.argmax(s))
        return float(s[i]), (float(X[i]), float(Y[i]), float(T[i]))

    def search(self, r, a, laser=(0.0, 0.0, 0.0), step=0.10, heading_step=math.radians(5),
               keep=15, min_on_walls=0.7, max_through=0.2, margin=0.15):
        """Search the whole map; a Result with the candidates, best first."""
        import time
        started = time.monotonic()
        if len(r) < 30:
            return Result('none', None, [], time.monotonic() - started)
        k = max(1, int(round(step / self.res)))
        rows, cols = np.nonzero(self.standable[::k, ::k])
        xs = self.ox + (cols * k + 0.5) * self.res
        ys = self.oy + (self.h - 1 - rows * k + 0.5) * self.res
        ts = np.arange(0.0, 2.0 * math.pi, heading_step)
        X, Y, T = np.repeat(xs, len(ts)), np.repeat(ys, len(ts)), np.tile(ts, len(xs))
        coarse = self.coarse(r[::2], a[::2], xs, ys, ts, laser).ravel()
        picked = []
        for i in np.argsort(-coarse):
            if coarse[i] <= 0.0 or len(picked) == keep:
                break
            if all(math.hypot(X[i] - p[0], Y[i] - p[1]) > 0.4
                   or abs(angle_diff(T[i], p[2])) > 0.5 for p in picked):
                picked.append((X[i], Y[i], T[i]))
        candidates = []
        for pose in picked:
            s, fine = self.refine(r, a, pose, laser)
            candidates.append(Candidate(s, self.through_walls(r, a, fine, laser), fine))
        candidates.sort(key=lambda c: -(c.on_walls - 2.0 * c.through))
        status, best = decide(candidates, min_on_walls, max_through, margin)
        return Result(status, best, candidates, time.monotonic() - started)


def compose(a, b):
    """Pose a, then the motion b in a's frame (x, y, yaw)."""
    x, y, t = a
    return (x + math.cos(t) * b[0] - math.sin(t) * b[1],
            y + math.sin(t) * b[0] + math.cos(t) * b[1], t + b[2])


def inverse(a):
    x, y, t = a
    return (-math.cos(t) * x - math.sin(t) * y, math.sin(t) * x - math.cos(t) * y, -t)


def with_earlier_look(matcher, candidates, earlier, motion, span=0.10,
                      aspan=math.radians(5)):
    """The candidates scored on an earlier scan too: where each would have been then
    (motion: how the robot moved since, by the odometry, in its earlier frame), the worse
    of the two scores counting. A spot that fits only one view (summer's room from the
    corridor, 2026-12-10) loses to the one both fit. earlier: (ranges, angles, laser)."""
    r, a, laser = earlier
    back = inverse(motion)
    out = []
    for c in candidates:
        then = matcher.check(r, a, compose(c.pose, back), laser, span, aspan)
        out.append(Candidate(min(c.on_walls, then.on_walls), max(c.through, then.through),
                             c.pose))
    return out


def local_candidates(matcher, r, a, poses, laser=(0.0, 0.0, 0.0)):
    """Candidates near given poses only (the earlier looks' candidates, where they are now
    after the turn), fitted on every second beam: a fraction of a whole-map search."""
    out = []
    for pose in poses:
        _, fine = matcher.refine(r[::2], a[::2], pose, laser, span=0.15, step=0.03,
                                 aspan=math.radians(8), astep=math.radians(1))
        s = float(matcher.fit(r, a, *(np.array([v]) for v in fine), laser)[0])
        out.append(Candidate(s, matcher.through_walls(r, a, fine, laser), fine))
    out.sort(key=lambda c: -(c.on_walls - 2.0 * c.through))
    return out


def with_views(matcher, candidates, views, span=0.04, aspan=math.radians(2)):
    """The candidates scored on every earlier look as well, averaged: views is a list of
    ((ranges, angles, laser), motion since that look, by the odometry). One look spoiled
    (legs right in front) no longer decides alone; a spot that fits only one look loses
    (summer's room from the corridor, 2026-12-10)."""
    out = []
    for c in candidates:
        walls, through = [c.on_walls], [c.through]
        for (r, a, laser), motion in views:
            then = matcher.check(r, a, compose(c.pose, inverse(motion)), laser, span, aspan)
            walls.append(then.on_walls)
            through.append(then.through)
        out.append(Candidate(sum(walls) / len(walls), sum(through) / len(through), c.pose))
    out.sort(key=lambda c: -(c.on_walls - 2.0 * c.through))
    return out


def is_strong(best, candidates, min_on_walls=0.8, max_through=0.12, margin=0.2,
              rival_through=0.25):
    """A find clear enough to give AMCL as sure, with no confirming turn: it fits well, and
    no other spot or heading (that is not through walls) comes within margin of it. On
    2026-12-10 right finds mostly scored 0.8-0.95; the one wrong find taken was 0.72 / 18 %
    and every other wrong one 0.68 or less."""
    if best is None or best.on_walls < min_on_walls or best.through > max_through:
        return False
    rivals = [c.on_walls for c in candidates if c is not best and c.through <= rival_through
              and (math.hypot(c.pose[0] - best.pose[0], c.pose[1] - best.pose[1]) > 0.4
                   or abs(angle_diff(c.pose[2], best.pose[2])) > 0.5)]
    return not rivals or best.on_walls - max(rivals) >= margin


def decide(candidates, min_on_walls=0.7, max_through=0.2, margin=0.15):
    """('found' | 'ambiguous' | 'none', best candidate or None)."""
    passing = sorted((c for c in candidates if c.passes(min_on_walls, max_through)),
                     key=lambda c: -c.on_walls)
    if not passing:
        return 'none', (candidates[0] if candidates else None)
    best = passing[0]
    for other in passing[1:]:
        distinct = (math.hypot(other.pose[0] - best.pose[0], other.pose[1] - best.pose[1]) > 0.4
                    or abs(angle_diff(other.pose[2], best.pose[2])) > 0.5)
        if distinct and best.on_walls - other.on_walls < margin:
            return 'ambiguous', best
    return 'found', best
