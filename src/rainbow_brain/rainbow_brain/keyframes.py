"""Photos taken on the move with the pose they were taken at, for relocalization.

docs/brain.md "Relocalization from photos". The brain takes a photo whenever AMCL
is sure, the robot turns slowly and the head is still; this module decides whether
a photo is wanted and keeps them in <root>/<map>/: one JPEG per photo and
index.json with each photo's camera pose in the map (x, y, yaw), when, brightness,
sharpness and AMCL's spread at the time.

Photos are kept per slot: a cell_m square of the map and one of `headings` camera
directions (a -> b and b -> a are different views of the same spot). A slot holds
per_slot photos; a new one replaces the one closest to it in brightness, so the
daylight and the lamp-light photos of a spot do not replace each other. Nothing
expires with time: a room visited rarely keeps its photos until the robot is back.
A slot that got a photo less than refresh_s ago takes no other (a pass through it
or standing still in it is one photo).
"""

import json
import math
import os
import time


def slot_of(x, y, yaw, cell_m=0.5, headings=8):
    """(column, row, heading) of a camera pose; heading 0 is centred on yaw 0."""
    step = 2.0 * math.pi / headings
    heading = int(math.floor((yaw + step / 2.0) / step)) % headings
    return int(math.floor(x / cell_m)), int(math.floor(y / cell_m)), heading


def measure(jpeg):
    """(brightness 0-255, sharpness) of a JPEG; sharpness is the variance of its Laplacian."""
    import cv2
    import numpy as np
    gray = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    if gray is None:
        return None
    return float(gray.mean()), float(cv2.Laplacian(gray, cv2.CV_64F).var())


class KeyframeStore:

    def __init__(self, root, map_name, cell_m=0.5, headings=8, per_slot=2, refresh_s=600.0,
                 clock=time.time, warn=print):
        self.dir = os.path.join(root, map_name)
        self.cell_m, self.headings = cell_m, headings
        self.per_slot, self.refresh_s = per_slot, refresh_s
        self.clock = clock
        self.index_path = os.path.join(self.dir, 'index.json')
        self.photos = {}            # id: {x, y, yaw, stamp, brightness, sharpness, ...}
        try:
            with open(self.index_path) as f:
                self.photos = json.load(f)
        except FileNotFoundError:
            pass
        except (OSError, ValueError) as e:
            warn(f'keyframes: cannot read {self.index_path} ({e}); starting empty')
        self.slots = {}             # slot: [ids]
        for photo_id, meta in self.photos.items():
            self.slots.setdefault(self.slot(meta), []).append(photo_id)

    def slot(self, meta):
        return slot_of(meta['x'], meta['y'], meta['yaw'], self.cell_m, self.headings)

    def wants(self, x, y, yaw):
        """True if a photo at this camera pose would be kept."""
        ids = self.slots.get(slot_of(x, y, yaw, self.cell_m, self.headings), [])
        newest = max((self.photos[i]['stamp'] for i in ids), default=None)
        return newest is None or self.clock() - newest >= self.refresh_s

    def add(self, jpeg, meta):
        """Keep a photo (meta: x, y, yaw, brightness and anything else); its id or None."""
        if not self.wants(meta['x'], meta['y'], meta['yaw']):
            return None
        slot = self.slot(meta)
        ids = self.slots.setdefault(slot, [])
        meta = dict(meta, stamp=self.clock())
        photo_id = f'{int(meta["stamp"] * 1000)}'
        while photo_id in self.photos:
            photo_id = str(int(photo_id) + 1)
        os.makedirs(self.dir, exist_ok=True)
        self._write(os.path.join(self.dir, f'{photo_id}.jpg'), jpeg)
        if len(ids) >= self.per_slot:
            old = min(ids, key=lambda i: abs(self.photos[i].get('brightness', 0.0)
                                             - meta.get('brightness', 0.0)))
            ids.remove(old)
            del self.photos[old]
            try:
                os.remove(os.path.join(self.dir, f'{old}.jpg'))
            except FileNotFoundError:
                pass
        ids.append(photo_id)
        self.photos[photo_id] = meta
        self._write(self.index_path, json.dumps(self.photos, indent=0).encode())
        return photo_id

    def path(self, photo_id):
        return os.path.join(self.dir, f'{photo_id}.jpg')

    @staticmethod
    def _write(path, data):
        tmp = path + '.tmp'
        with open(tmp, 'wb') as f:
            f.write(data)
        os.replace(tmp, path)
