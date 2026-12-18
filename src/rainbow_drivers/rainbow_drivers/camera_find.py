"""Find a CSI camera's /dev/video index by its sensor's name.

The kernel numbers the video devices in the order the CSI ports finish probing at
boot, which is not fixed: the ToF was /dev/video8 (the RGB camera's port first)
until a boot on 2026-12-18 probed the ToF's port first; /dev/video8 was then the
RGB camera, owned by the Hailo container, and the ToF never opened.

Each CSI receiver has its own media controller device; its entities include the
sensor (e.g. "arducam-pivariety 10-000c"). The camera's index is the lowest
numbered video device of that receiver (its first capture node, csi2_ch0 on the
Pi 5, the one the Arducam SDK opens).
"""

import fcntl
import os
import re
import struct

# struct media_entity_desc is 256 bytes: id (u32), name (char[32]), ...
_ENTITY_DESC_SIZE = 256
_MEDIA_IOC_ENUM_ENTITIES = 0xC0000000 | (_ENTITY_DESC_SIZE << 16) | (ord('|') << 8) | 0x01
_MEDIA_ENT_ID_FLAG_NEXT = 1 << 31


def media_entity_names(dev_path):
    """Names of the entities of a media controller device (e.g. /dev/media0)."""
    names = []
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
            entity_id = struct.unpack_from('I', buf, 0)[0]
            names.append(bytes(buf[4:36]).split(b'\0', 1)[0].decode(errors='replace'))
    finally:
        os.close(fd)
    return names


def _number(name):
    m = re.search(r'(\d+)$', name)
    return int(m.group(1)) if m else -1


def find_camera_index(sensor_prefix, sys_root='/sys', dev_root='/dev',
                      entity_names=media_entity_names):
    """The /dev/video index of the camera whose sensor's name starts with sensor_prefix.

    Returns None when no media device has such a sensor.
    """
    media_dir = os.path.join(sys_root, 'class', 'media')
    video_dir = os.path.join(sys_root, 'class', 'video4linux')
    try:
        medias = sorted(os.listdir(media_dir), key=_number)
        videos = [v for v in os.listdir(video_dir) if v.startswith('video')]
    except OSError:
        return None
    for media in medias:
        try:
            names = entity_names(os.path.join(dev_root, media))
        except OSError:
            continue
        if not any(n.startswith(sensor_prefix) for n in names):
            continue
        receiver = os.path.realpath(os.path.join(media_dir, media, 'device'))
        indices = [_number(v) for v in videos
                   if os.path.realpath(os.path.join(video_dir, v, 'device')) == receiver]
        if indices:
            return min(indices)
    return None
