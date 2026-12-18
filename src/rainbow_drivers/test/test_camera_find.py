import os

from rainbow_drivers.camera_find import find_camera_index, MEDIA_ENT_F_IO_V4L

TOF = 'arducam-pivariety 10-000c'
RGB = 'imx708_wide_noir'
SUBDEV = 0x00020001


def make_dev(tmp_path, ports):
    """ports: {media number: (first video number, sensor name)}; 8 video nodes each.

    Video node N has device number (81, 100 + N), unrelated to N's order on purpose.
    """
    dev = tmp_path / 'dev'
    dev.mkdir()
    media = {}
    for number, (first_video, sensor) in ports.items():
        (dev / f'media{number}').touch()
        entities = [('csi2', SUBDEV, (0, 0)), (sensor, SUBDEV, (0, 0))]
        for n in range(first_video, first_video + 8):
            (dev / f'video{n}').touch()
            entities.append((f'rp1-cfe-node{n}', MEDIA_ENT_F_IO_V4L, (81, 100 + n)))
        media[f'media{number}'] = entities
    # the ISP: no sensor
    (dev / 'media3').touch()
    media['media3'] = [('pispbe', SUBDEV, (0, 0))]
    (dev / 'video20').touch()
    return (str(dev), lambda path: media[os.path.basename(path)],
            lambda path: (81, 100 + int(os.path.basename(path)[5:])))


def find(prefix, dev):
    root, entities, number = dev
    return find_camera_index(prefix, root, entities=entities, device_number=number)


def test_tof_on_second_port(tmp_path):
    dev = make_dev(tmp_path, {0: (0, RGB), 1: (8, TOF)})
    assert find('arducam-pivariety', dev) == 8


def test_tof_probed_first(tmp_path):
    # The boot of 2026-12-18: the ToF's port took video0, the RGB camera video8
    dev = make_dev(tmp_path, {0: (0, TOF), 2: (8, RGB)})
    assert find('arducam-pivariety', dev) == 0
    assert find('imx708', dev) == 8


def test_no_such_sensor(tmp_path):
    dev = make_dev(tmp_path, {0: (0, RGB)})
    assert find('arducam-pivariety', dev) is None


def test_unreadable_media_device_skipped(tmp_path):
    root, entities, number = make_dev(tmp_path, {0: (0, RGB), 1: (8, TOF)})

    def flaky(path):
        if path.endswith('media0'):
            raise OSError('busy')
        return entities(path)
    assert find('arducam-pivariety', (root, flaky, number)) == 8


def test_no_dev(tmp_path):
    assert find_camera_index('arducam-pivariety', str(tmp_path / 'nothing')) is None
