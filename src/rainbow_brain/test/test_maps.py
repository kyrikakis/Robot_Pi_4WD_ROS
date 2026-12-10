"""Tests for the saved maps on the data volume (no ROS needed):
python3 -m pytest src/rainbow_brain/test."""

import os

import numpy as np
import pytest
from rainbow_brain.maps import active_map, clean_name, grid_to_pgm, MapStore, pgm_size
import yaml


def make_seed(tmp_path, name='home_live'):
    seed = tmp_path / 'seed'
    seed.mkdir()
    (seed / f'{name}.yaml').write_text(f'image: {name}.pgm\nresolution: 0.02\n'
                                       'origin: [-1.0, -2.0, 0]\n')
    (seed / f'{name}.pgm').write_bytes(grid_to_pgm([0] * 12, 4, 3))
    (seed / f'{name}.posegraph').write_bytes(b'graph')
    (seed / f'{name}.data').write_bytes(b'data')
    (seed / 'README.txt').write_text('not a map')
    return str(seed)


@pytest.fixture
def store(tmp_path):
    s = MapStore(str(tmp_path / 'data'), make_seed(tmp_path), 'home_live')
    s.seed()
    return s


def test_clean_name():
    assert clean_name('  Upstairs Flat ') == 'upstairs_flat'
    assert clean_name('home-2') == 'home-2'
    for bad in ('', '../etc', 'a/b', 'x' * 41, '_x', 'kitchen!'):
        with pytest.raises(ValueError):
            clean_name(bad)


def test_grid_to_pgm_flips_and_thresholds():
    # 2 x 2: bottom row (first in the grid) unknown, occupied; top row free, 50 %
    pgm = grid_to_pgm([-1, 100, 0, 50], 2, 2)
    assert pgm.startswith(b'P5\n')
    assert pgm.endswith(bytes([254, 205, 205, 0]))


def test_pgm_size(tmp_path):
    path = tmp_path / 'm.pgm'
    path.write_bytes(grid_to_pgm(np.zeros(6, dtype=np.int8), 3, 2))
    assert pgm_size(str(path)) == (3, 2)
    assert pgm_size(str(tmp_path / 'none.pgm')) is None


def test_seed_once_and_active(store, tmp_path):
    assert store.names() == ['home_live']
    assert store.active() == 'home_live'
    assert store.can_continue('home_live')
    assert store.seed() == []                 # not again on a volume with maps
    info = store.catalog()[0]
    assert info['active'] and info['width_m'] == 0.1 and info['height_m'] == 0.1
    assert info['places'] == 0 and not info['backup']


def test_save_new_map_update_with_backup_and_use(store):
    stem = os.path.join(store.root, '.tmp-flat')
    store.write_grid(stem, [0, 100, -1, 0, 0, 0], 3, 2, 0.05, (1.0, 2.0, 0.0))
    for ext in ('.posegraph', '.data'):
        open(stem + ext, 'wb').write(b'x')
    store.install(stem, 'flat')
    assert store.names() == ['flat', 'home_live']
    meta = yaml.safe_load(open(store.path('flat')))
    assert meta['image'] == 'flat.pgm' and meta['origin'] == [1.0, 2.0, 0.0]
    # unknown (205: occupancy 0.19608) must load as unknown, not free
    assert meta['free_thresh'] < (255 - 205) / 255.0 < meta['occupied_thresh']
    assert not os.path.exists(stem + '.yaml')
    # an update keeps the old one
    store.write_grid(stem, [0] * 6, 3, 2, 0.05, (0.0, 0.0, 0.0))
    store.install(stem, 'flat')
    assert os.path.exists(os.path.join(store.backup_dir, 'flat.pgm'))
    assert store.info('flat')['backup']
    store.set_active('flat')
    assert store.active() == 'flat'
    with pytest.raises(ValueError):
        store.set_active('nowhere')


def test_rename_takes_places_photos_and_pose(store):
    data = store.data_dir
    os.makedirs(os.path.join(data, 'places'))
    with open(os.path.join(data, 'places', 'home_live.yaml'), 'w') as f:
        yaml.safe_dump({'map': 'home_live', 'places': {'sofa': {}}}, f)
    os.makedirs(os.path.join(data, 'keyframes', 'home_live'))
    store.save_pose('home_live', 1, 2, 0.5)
    assert store.rename('home_live', 'Ground Floor') == 'ground_floor'
    assert store.names() == ['ground_floor'] and store.active() == 'ground_floor'
    assert yaml.safe_load(open(store.path('ground_floor')))['image'] == 'ground_floor.pgm'
    assert store.can_continue('ground_floor')
    places = yaml.safe_load(open(os.path.join(data, 'places', 'ground_floor.yaml')))
    assert places['map'] == 'ground_floor' and 'sofa' in places['places']
    assert os.path.isdir(os.path.join(data, 'keyframes', 'ground_floor'))
    pose = yaml.safe_load(open(os.path.join(data, 'last_pose', 'ground_floor.yaml')))
    assert pose['map'] == 'ground_floor' and pose['x'] == 1
    assert store.info('ground_floor')['places'] == 1


def test_rename_refuses_existing_name(store):
    stem = os.path.join(store.root, '.tmp-x')
    store.write_grid(stem, [0], 1, 1, 0.05, (0, 0, 0))
    store.install(stem, 'other')
    with pytest.raises(ValueError):
        store.rename('home_live', 'other')


def test_delete_not_the_active_one(store):
    with pytest.raises(ValueError):
        store.delete('home_live')
    stem = os.path.join(store.root, '.tmp-x')
    store.write_grid(stem, [0], 1, 1, 0.05, (0, 0, 0))
    store.install(stem, 'old')
    store.copy_extras('home_live', 'old')
    store.save_pose('old', 0, 0, 0)
    store.delete('old')
    assert store.names() == ['home_live']
    assert not os.path.exists(store.extra('old', 'last_pose'))


def test_copy_extras_retags_places(store):
    data = store.data_dir
    os.makedirs(os.path.join(data, 'places'))
    with open(os.path.join(data, 'places', 'home_live.yaml'), 'w') as f:
        yaml.safe_dump({'map': 'home_live', 'places': {'sofa': {}}}, f)
    os.makedirs(os.path.join(data, 'keyframes', 'home_live'))
    open(os.path.join(data, 'keyframes', 'home_live', 'index.json'), 'w').write('[]')
    store.copy_extras('home_live', 'copy')
    assert yaml.safe_load(open(store.extra('copy', 'places')))['map'] == 'copy'
    assert os.path.exists(os.path.join(store.extra('copy', 'keyframes'), 'index.json'))


def test_active_map_for_the_launch_files(tmp_path):
    seed = make_seed(tmp_path)
    name, path = active_map(str(tmp_path / 'data'), seed, 'home_live')
    assert name == 'home_live' and path == str(tmp_path / 'data' / 'maps' / 'home_live.yaml')
    if os.geteuid() == 0:
        return                  # root writes anyway
    # a volume that cannot be written: the seed's own copy
    ro = tmp_path / 'ro'
    ro.mkdir()
    os.chmod(ro, 0o500)
    try:
        name, path = active_map(str(ro / 'data'), seed, 'home_live')
        assert path == os.path.join(seed, 'home_live.yaml')
    finally:
        os.chmod(ro, 0o700)
