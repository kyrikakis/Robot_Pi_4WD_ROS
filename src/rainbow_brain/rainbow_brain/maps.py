"""The saved maps, on the data volume (no ROS here; the mapper node uses it).

Each map is <data_dir>/maps/<name>.yaml and .pgm (map_server's format, for AMCL) and,
when made by slam_toolbox here, .posegraph and .data (its pose graph: mapping can go
on from it later). <data_dir>/maps/active names the map localization uses; the
localization and brain launch files read it (active_map). The repo's maps/ only seeds
an empty volume (seed): maps are robot data, made and changed at runtime.

What belongs to a map elsewhere on the volume, by its name: places/<name>.yaml (the
brain's places), keyframes/<name>/ (photos for relocalization), last_pose/<name>.yaml
(pose_keeper). Rename and delete take them along; a map saved under a new name from
a continued one gets copies (the same map frame, so the places stay right).

Updating a map keeps the previous version in maps/backup/ (one per map).
"""

import os
import re
import shutil
import time

import numpy as np
import yaml

EXTS = ('.yaml', '.pgm', '.posegraph', '.data')
NAME_RE = re.compile(r'^[a-z0-9][a-z0-9_-]{0,39}$')
# Cells (0-100) written as occupied from 65 %, free up to 25 % (map_saver's)
OCCUPIED, FREE = 65, 25
# The yaml's free_thresh must stay under unknown's 205 grey (occupancy 0.19608), as
# map_saver writes it: at 0.25 map_server loaded every unknown pixel as free (the first
# maps saved here, 2026-12-10: unexplored space was free for the page, AMCL and Nav2)
FREE_THRESH = 0.196


def clean_name(text):
    """Return a map name from what a person typed ("Upstairs Flat" -> "upstairs_flat").

    Raises ValueError with a reason fit for the page.
    """
    name = re.sub(r'\s+', '_', str(text).strip().lower())
    if not NAME_RE.match(name):
        raise ValueError('a map name is 1-40 letters, digits, "-" or "_" '
                         '(spaces become "_")')
    return name


def atomic_write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def pgm_size(path):
    """(width, height) from a binary PGM's header, or None."""
    try:
        with open(path, 'rb') as f:
            head = f.read(256)
    except OSError:
        return None
    fields = []
    for line in head.split(b'\n'):
        if line.startswith(b'#'):
            continue
        fields += line.split()
        if len(fields) >= 3:
            break
    if len(fields) < 3 or fields[0] != b'P5':
        return None
    try:
        return int(fields[1]), int(fields[2])
    except ValueError:
        return None


def grid_to_pgm(data, width, height):
    """Return PGM bytes (P5, map_saver's trinary values) of an OccupancyGrid's data.

    The grid's first row is at the origin (bottom); the image's first row is its top.
    """
    grid = np.asarray(data, dtype=np.int8).reshape(height, width)[::-1]
    img = np.full(grid.shape, 205, dtype=np.uint8)
    img[(grid >= 0) & (grid <= FREE)] = 254
    img[grid >= OCCUPIED] = 0
    return b'P5\n# CREATOR: rainbow mapper\n%d %d\n255\n' % (width, height) + img.tobytes()


class MapStore:

    def __init__(self, data_dir, seed_dir='', default=''):
        self.data_dir = data_dir
        self.root = os.path.join(data_dir, 'maps')
        self.backup_dir = os.path.join(self.root, 'backup')
        self.seed_dir = seed_dir
        self.default = default

    # Files

    def path(self, name, ext='.yaml'):
        return os.path.join(self.root, name + ext)

    def names(self):
        try:
            files = os.listdir(self.root)
        except OSError:
            return []
        return sorted(f[:-5] for f in files
                      if f.endswith('.yaml') and NAME_RE.match(f[:-5]))

    def exists(self, name):
        return os.path.isfile(self.path(name))

    def can_continue(self, name):
        return all(os.path.isfile(self.path(name, e)) for e in ('.posegraph', '.data'))

    def seed(self):
        """Copy the repo's maps onto an empty volume; returns the names copied."""
        if self.names() or not self.seed_dir or not os.path.isdir(self.seed_dir):
            return []
        os.makedirs(self.root, exist_ok=True)
        copied = []
        for f in sorted(os.listdir(self.seed_dir)):
            stem, ext = os.path.splitext(f)
            if ext not in EXTS or not NAME_RE.match(stem):
                continue
            target = self.path(stem, ext)
            if os.path.exists(target):
                continue        # another launch seeding at the same moment
            tmp = f'{target}.seed-{os.getpid()}'
            shutil.copyfile(os.path.join(self.seed_dir, f), tmp)
            os.replace(tmp, target)
            if ext == '.yaml':
                copied.append(stem)
        return copied

    # The active map

    def active(self):
        """Return the map localization uses: maps/active, else default, else the first."""
        try:
            with open(os.path.join(self.root, 'active')) as f:
                name = f.read().strip()
            if self.exists(name):
                return name
        except OSError:
            pass
        if self.default and self.exists(self.default):
            return self.default
        names = self.names()
        return names[0] if names else ''

    def set_active(self, name):
        if not self.exists(name):
            raise ValueError(f'there is no map {name}')
        atomic_write(os.path.join(self.root, 'active'), name + '\n')

    # About the maps

    def info(self, name):
        out = {'name': name, 'can_continue': self.can_continue(name),
               'backup': os.path.isfile(os.path.join(self.backup_dir, name + '.yaml'))}
        try:
            out['saved'] = time.strftime('%Y-%m-%d %H:%M',
                                         time.localtime(os.path.getmtime(self.path(name))))
            with open(self.path(name)) as f:
                meta = yaml.safe_load(f) or {}
            res = float(meta.get('resolution', 0.05))
            size = pgm_size(os.path.join(self.root, str(meta.get('image', name + '.pgm'))))
            out['resolution'] = res
            if size:
                out['width_m'] = round(size[0] * res, 1)
                out['height_m'] = round(size[1] * res, 1)
        except (OSError, yaml.YAMLError, TypeError, ValueError, AttributeError):
            out['broken'] = True
        places = self.extra(name, 'places')
        try:
            with open(places) as f:
                out['places'] = len((yaml.safe_load(f) or {}).get('places') or {})
        except (OSError, yaml.YAMLError, AttributeError):
            out['places'] = 0
        return out

    def catalog(self):
        active = self.active()
        return [dict(self.info(n), active=n == active) for n in self.names()]

    # Writing

    def write_grid(self, stem, data, width, height, resolution, origin):
        """Write stem.pgm and stem.yaml (map_server's format) from an OccupancyGrid."""
        os.makedirs(os.path.dirname(stem), exist_ok=True)
        with open(stem + '.pgm', 'wb') as f:
            f.write(grid_to_pgm(data, width, height))
            f.flush()
            os.fsync(f.fileno())
        meta = {'image': os.path.basename(stem) + '.pgm', 'mode': 'trinary',
                'resolution': float(resolution),
                'origin': [float(round(v, 4)) for v in origin],
                'negate': 0, 'occupied_thresh': OCCUPIED / 100.0, 'free_thresh': FREE_THRESH}
        atomic_write(stem + '.yaml', yaml.safe_dump(meta, sort_keys=False))

    def install(self, tmp_stem, name):
        """Move the files tmp_stem.* in as map name; an old map name goes to backup/."""
        if self.exists(name):
            os.makedirs(self.backup_dir, exist_ok=True)
            for ext in EXTS:
                old = os.path.join(self.backup_dir, name + ext)
                if os.path.exists(old):
                    os.remove(old)
            for ext in EXTS:
                if os.path.exists(self.path(name, ext)):
                    os.replace(self.path(name, ext), os.path.join(self.backup_dir, name + ext))
        for ext in EXTS:
            src = tmp_stem + ext
            if not os.path.exists(src):
                continue
            if ext == '.yaml':
                continue                # last: the map exists once its yaml does
            os.replace(src, self.path(name, ext))
        with open(tmp_stem + '.yaml') as f:
            meta = yaml.safe_load(f)
        meta['image'] = name + '.pgm'
        atomic_write(self.path(name), yaml.safe_dump(meta, sort_keys=False))
        os.remove(tmp_stem + '.yaml')

    # What belongs to a map elsewhere on the volume

    def extra(self, name, kind):
        if kind == 'places':
            return os.path.join(self.data_dir, 'places', name + '.yaml')
        if kind == 'last_pose':
            return os.path.join(self.data_dir, 'last_pose', name + '.yaml')
        return os.path.join(self.data_dir, 'keyframes', name)

    def _retag(self, path, name):
        """Set the 'map' field of a places or last_pose file to name."""
        try:
            with open(path) as f:
                data = yaml.safe_load(f) or {}
        except (OSError, yaml.YAMLError):
            return
        if isinstance(data, dict):
            data['map'] = name
            atomic_write(path, yaml.safe_dump(data, sort_keys=False, allow_unicode=True))

    def save_pose(self, name, x, y, yaw):
        """Where the robot is on map name, for pose_keeper (its file format)."""
        data = {'map': name, 'x': round(float(x), 3), 'y': round(float(y), 3),
                'yaw': round(float(yaw), 4), 'saved': time.strftime('%Y-%m-%d %H:%M:%S')}
        atomic_write(self.extra(name, 'last_pose'), yaml.safe_dump(data))

    def forget_pose(self, name):
        try:
            os.remove(self.extra(name, 'last_pose'))
        except OSError:
            pass

    def copy_extras(self, src, dst):
        """Copy map src's places and photos to map dst (the same map frame)."""
        places = self.extra(src, 'places')
        if os.path.isfile(places):
            shutil.copyfile(places, self.extra(dst, 'places') + '.tmp')
            os.replace(self.extra(dst, 'places') + '.tmp', self.extra(dst, 'places'))
            self._retag(self.extra(dst, 'places'), dst)
        photos = self.extra(src, 'keyframes')
        if os.path.isdir(photos):
            shutil.rmtree(self.extra(dst, 'keyframes'), ignore_errors=True)
            shutil.copytree(photos, self.extra(dst, 'keyframes'))

    # Changes (ValueError with a reason fit for the page)

    def rename(self, old, new):
        new = clean_name(new)
        if not self.exists(old):
            raise ValueError(f'there is no map {old}')
        if self.exists(new):
            raise ValueError(f'a map called {new} exists already')
        was_active = self.active() == old
        for ext in EXTS:
            if ext != '.yaml' and os.path.exists(self.path(old, ext)):
                os.replace(self.path(old, ext), self.path(new, ext))
            backup = os.path.join(self.backup_dir, old + ext)
            if os.path.exists(backup):
                os.replace(backup, os.path.join(self.backup_dir, new + ext))
        with open(self.path(old)) as f:
            meta = yaml.safe_load(f) or {}
        meta['image'] = new + '.pgm'
        atomic_write(self.path(new), yaml.safe_dump(meta, sort_keys=False))
        os.remove(self.path(old))
        for kind in ('places', 'last_pose', 'keyframes'):
            if os.path.exists(self.extra(old, kind)):
                os.makedirs(os.path.dirname(self.extra(new, kind)), exist_ok=True)
                os.replace(self.extra(old, kind), self.extra(new, kind))
                if kind != 'keyframes':
                    self._retag(self.extra(new, kind), new)
        if was_active:
            self.set_active(new)
        return new

    def delete(self, name):
        if not self.exists(name):
            raise ValueError(f'there is no map {name}')
        if self.active() == name:
            raise ValueError(f'{name} is the map in use: use another one first')
        for ext in EXTS:
            for path in (self.path(name, ext), os.path.join(self.backup_dir, name + ext)):
                if os.path.exists(path):
                    os.remove(path)
        for kind in ('places', 'last_pose'):
            if os.path.exists(self.extra(name, kind)):
                os.remove(self.extra(name, kind))
        shutil.rmtree(self.extra(name, 'keyframes'), ignore_errors=True)


def active_map(data_dir, seed_dir, default):
    """Return (name, yaml path) of the map to localize on, seeding an empty volume first.

    For the launch files; falls back to the seed's copy of default if the volume
    cannot be written.
    """
    store = MapStore(data_dir, seed_dir, default)
    try:
        store.seed()
    except OSError:
        pass
    name = store.active()
    if name:
        return name, store.path(name)
    return default, os.path.join(seed_dir, default + '.yaml')
