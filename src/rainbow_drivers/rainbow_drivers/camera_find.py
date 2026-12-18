"""Find a CSI camera's /dev/video index by its sensor's name.

The kernel numbers the video devices in the order the CSI ports finish probing at
boot, which is not fixed: the ToF was /dev/video8 (the RGB camera's port first)
until a boot on 2026-12-18 probed the ToF's port first; /dev/video8 was then the
RGB camera, owned by the Hailo container, and the ToF never opened.

Each CSI receiver has its own media controller device (/dev/mediaN); its entities
include the sensor (e.g. "arducam-pivariety 10-000c") and the receiver's video
nodes with their device numbers. The camera's index is the lowest numbered of
those video nodes (its first capture node, csi2_ch0 on the Pi 5, the one the
Arducam SDK opens). Only /dev is used: the robot container has no
/sys/class/media.
"""

import fcntl
import os
import re
import struct

# struct media_entity_desc (256 bytes): id u32, name char[32], type u32,
# revision u32, flags u32, group_id u32, pads u16, links u16, reserved u32[4],
# then a union whose dev member is {major u32, minor u32} (offset 72)
_ENTITY_DESC_SIZE = 256
_MEDIA_IOC_ENUM_ENTITIES = 0xC0000000 | (_ENTITY_DESC_SIZE << 16) | (ord('|') << 8) | 0x01
_MEDIA_ENT_ID_FLAG_NEXT = 1 << 31
MEDIA_ENT_F_IO_V4L = 0x00010001     # a V4L2 video device node


def media_entities(dev_path):
    """(name, type, (major, minor)) of each entity of a media device (/dev/mediaN)."""
    entities = []
    fd = os.open(dev_path, os.O_RDWR | os.O_NONBLOCK)
    try:
        entity_id = 0
        while True:
            buf = bytearray(_ENTITY_DESC_SIZE)
            struct.pack_into('I', buf, 0, entity_id | _MEDIA_ENT_ID_FLAG_NEXT)
            try:
                fcntl.ioctl(fd, _MEDIA_IOC_ENUM_ENTITIES, buf)
            except OSError:
                break                   # EINVAL: no more entities
            entity_id, = struct.unpack_from('I', buf, 0)
            name = bytes(buf[4:36]).split(b'\0', 1)[0].decode(errors='replace')
            kind, = struct.unpack_from('I', buf, 36)
            major, minor = struct.unpack_from('II', buf, 72)
            entities.append((name, kind, (major, minor)))
    finally:
        os.close(fd)
    return entities


def _device_number(path):
    rdev = os.stat(path).st_rdev
    return os.major(rdev), os.minor(rdev)


def _numbered(dev_root, prefix):
    """{N: path} of dev_root/<prefix>N."""
    try:
        names = os.listdir(dev_root)
    except OSError:
        return {}
    found = {}
    for name in names:
        m = re.fullmatch(prefix + r'(\d+)', name)
        if m:
            found[int(m.group(1))] = os.path.join(dev_root, name)
    return found


def find_camera_index(sensor_prefix, dev_root='/dev', entities=media_entities,
                      device_number=_device_number):
    """The /dev/video index of the camera whose sensor's name starts with sensor_prefix.

    Returns None when no media device has such a sensor.
    """
    videos = None
    for _, media in sorted(_numbered(dev_root, 'media').items()):
        try:
            found = entities(media)
        except OSError:
            continue
        if not any(name.startswith(sensor_prefix) for name, _, _ in found):
            continue
        nodes = {dev for _, kind, dev in found if kind == MEDIA_ENT_F_IO_V4L}
        if videos is None:
            videos = {}
            for index, path in _numbered(dev_root, 'video').items():
                try:
                    videos[index] = device_number(path)
                except OSError:
                    pass
        indices = [index for index, dev in videos.items() if dev in nodes]
        if indices:
            return min(indices)
    return None
