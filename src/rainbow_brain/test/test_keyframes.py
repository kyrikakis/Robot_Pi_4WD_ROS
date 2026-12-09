"""Tests for the photo store: python3 -m pytest src/rainbow_brain/test."""

import math

from rainbow_brain.keyframes import KeyframeStore, slot_of


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def photo(x, y, yaw, brightness=120.0):
    return {'x': x, 'y': y, 'yaw': yaw, 'brightness': brightness}


def test_slots_split_by_cell_and_direction():
    assert slot_of(0.1, 0.1, 0.0) == slot_of(0.4, 0.4, math.radians(20))
    assert slot_of(0.1, 0.1, 0.0) != slot_of(0.6, 0.1, 0.0)
    # a -> b and b -> a at the same spot are different views
    assert slot_of(0.1, 0.1, 0.0)[2] == 0 and slot_of(0.1, 0.1, math.pi)[2] == 4
    assert slot_of(0.1, 0.1, -math.radians(20))[2] == 0       # heading 0 is centred on 0
    assert slot_of(0.1, 0.1, -math.radians(30))[2] == 7
    assert slot_of(-0.1, 0.0, 0.0)[0] == -1


def test_one_photo_per_slot_per_refresh(tmp_path):
    clock = Clock()
    store = KeyframeStore(str(tmp_path), 'home', refresh_s=600, clock=clock)
    assert store.add(b'a', photo(0.1, 0.1, 0.0))
    assert not store.wants(0.2, 0.2, 0.1)                       # same pass
    assert store.add(b'b', photo(0.2, 0.2, 0.1)) is None
    assert store.wants(0.2, 0.2, math.pi)                       # the other way
    clock.t += 600
    assert store.wants(0.2, 0.2, 0.1)


def test_full_slot_replaces_the_closest_brightness_and_never_expires(tmp_path):
    clock = Clock()
    store = KeyframeStore(str(tmp_path), 'home', per_slot=2, refresh_s=600, clock=clock)
    day = store.add(b'day', photo(0.1, 0.1, 0.0, brightness=150))
    clock.t += 600
    lamp = store.add(b'lamp', photo(0.1, 0.1, 0.0, brightness=40))
    clock.t += 365 * 86400                                      # a year later: still there
    day2 = store.add(b'day2', photo(0.1, 0.1, 0.0, brightness=140))
    assert set(store.photos) == {lamp, day2} and day not in store.photos
    assert not (tmp_path / 'home' / f'{day}.jpg').exists()
    assert (tmp_path / 'home' / f'{day2}.jpg').read_bytes() == b'day2'


def test_kept_across_restarts_per_map(tmp_path):
    clock = Clock()
    store = KeyframeStore(str(tmp_path), 'home', clock=clock)
    photo_id = store.add(b'a', {**photo(1.0, 2.0, 0.5), 'sharpness': 80.0})
    again = KeyframeStore(str(tmp_path), 'home', clock=clock)
    assert again.photos[photo_id]['sharpness'] == 80.0
    assert not again.wants(1.0, 2.0, 0.5)
    assert KeyframeStore(str(tmp_path), 'other_map', clock=clock).photos == {}


def test_broken_index_starts_empty(tmp_path):
    (tmp_path / 'home').mkdir()
    (tmp_path / 'home' / 'index.json').write_text('{not json')
    warnings = []
    store = KeyframeStore(str(tmp_path), 'home', warn=warnings.append)
    assert store.photos == {} and warnings
