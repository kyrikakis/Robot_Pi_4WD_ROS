import os

from rainbow_drivers.camera_find import find_camera_index

TOF = 'arducam-pivariety 10-000c'
RGB = 'imx708_wide_noir'


def make_sysfs(tmp_path, ports):
    """ports: {csi device name: (media number, first video number, sensor name)}."""
    sys_root = tmp_path / 'sys'
    devices = sys_root / 'devices'
    (sys_root / 'class' / 'media').mkdir(parents=True)
    (sys_root / 'class' / 'video4linux').mkdir(parents=True)
    sensors = {}
    for csi, (media, first_video, sensor) in ports.items():
        dev = devices / csi
        dev.mkdir(parents=True)
        m = sys_root / 'class' / 'media' / f'media{media}'
        m.mkdir()
        os.symlink(dev, m / 'device')
        sensors[f'media{media}'] = ['csi2', 'pisp-fe', sensor]
        for i in range(first_video, first_video + 8):
            v = sys_root / 'class' / 'video4linux' / f'video{i}'
            v.mkdir()
            os.symlink(dev, v / 'device')
    # the ISP's media device: no sensor
    isp = devices / 'pisp_be'
    isp.mkdir()
    m = sys_root / 'class' / 'media' / 'media3'
    m.mkdir()
    os.symlink(isp, m / 'device')
    sensors['media3'] = ['pispbe', 'pispbe-input']
    return str(sys_root), lambda path: sensors[os.path.basename(path)]


def test_tof_on_second_port(tmp_path):
    sys_root, names = make_sysfs(tmp_path, {
        '1f00128000.csi': (0, 0, RGB), '1f00110000.csi': (1, 8, TOF)})
    assert find_camera_index('arducam-pivariety', sys_root, entity_names=names) == 8


def test_tof_probed_first(tmp_path):
    # The boot of 2026-12-18: the ToF's port took video0, the RGB camera video8
    sys_root, names = make_sysfs(tmp_path, {
        '1f00110000.csi': (0, 0, TOF), '1f00128000.csi': (2, 8, RGB)})
    assert find_camera_index('arducam-pivariety', sys_root, entity_names=names) == 0
    assert find_camera_index('imx708', sys_root, entity_names=names) == 8


def test_no_such_sensor(tmp_path):
    sys_root, names = make_sysfs(tmp_path, {'1f00128000.csi': (0, 0, RGB)})
    assert find_camera_index('arducam-pivariety', sys_root, entity_names=names) is None


def test_unreadable_media_device_skipped(tmp_path):
    sys_root, names = make_sysfs(tmp_path, {
        '1f00128000.csi': (0, 0, RGB), '1f00110000.csi': (1, 8, TOF)})

    def flaky(path):
        if path.endswith('media0'):
            raise OSError('busy')
        return names(path)
    assert find_camera_index('arducam-pivariety', sys_root, entity_names=flaky) == 8


def test_no_sysfs(tmp_path):
    assert find_camera_index('arducam-pivariety', str(tmp_path / 'nothing')) is None
