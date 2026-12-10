"""Pure helpers for the web UI: grids to PNG, poses, scans, paths, velocities.

No ROS imports here, so the tests run without a ROS install.
"""

import math
import struct

import numpy as np

try:
    import cv2
except ImportError:      # the tests can run without OpenCV; encode_png needs it
    cv2 = None


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw):
    """(x, y, z, w) of a rotation about +z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def compose(a, b):
    """Pose a then pose b, each (x, y, yaw) in 2D: b expressed in a's frame."""
    ax, ay, ayaw = a
    bx, by, byaw = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    return ax + c * bx - s * by, ay + s * bx + c * by, ayaw + byaw


UNKNOWN_BGR = (105, 99, 94)   # unexplored on the map: mid grey, a little blue (BGR)


def map_rgba(data, width, height):
    """Turn an OccupancyGrid into an RGBA image, row 0 at the top (the grid's last row).

    Free cells (explored) light, occupied ones (walls, things) near black, unknown cells
    (unexplored) a mid grey, so walls show against both and the map's own unknown is
    not the page's background.
    """
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)[::-1]
    known = grid >= 0
    occ = np.clip(grid, 0, 100).astype(np.float32) / 100.0
    # free 0 -> 232, occupied 100 -> 24 (BGR grey, same on every channel)
    grey = (232.0 - occ * 208.0).astype(np.uint8)
    img = np.zeros((height, width, 4), dtype=np.uint8)
    img[..., 0] = grey
    img[..., 1] = grey
    img[..., 2] = grey
    img[~known, :3] = UNKNOWN_BGR
    img[..., 3] = 255
    return img


def costmap_rgba(data, width, height):
    """Turn a costmap OccupancyGrid (0-100, -1 unknown) into a translucent RGBA image.

    Free space is transparent; cost grows from faint blue to purple; the inscribed
    (99) and lethal (100) cells are bright red and magenta.
    """
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)[::-1]
    t = np.clip(grid, 0, 100).astype(np.float32) / 100.0
    img = np.zeros((height, width, 4), dtype=np.uint8)   # BGRA
    img[..., 0] = (255 * (1.0 - 0.3 * t)).astype(np.uint8)
    img[..., 1] = (60 * (1.0 - t)).astype(np.uint8)
    img[..., 2] = (90 + 140 * t).astype(np.uint8)
    img[..., 3] = np.where(grid > 0, 40 + 150 * t, 0).astype(np.uint8)
    lethal = grid >= 99
    img[lethal] = (60, 0, 255, 210)
    img[grid == 100] = (255, 0, 255, 220)
    return img


def voxel_columns(data, point_step, offsets, frame, cell=0.02):
    """Voxel centres (a PointCloud2's float32 x, y, z) as columns seen from above.

    frame is the cloud's frame in the map, (x, y, yaw); offsets the byte offsets of
    x, y, z in each point. Returns an int16 array of (x, y, top) in cm in the map,
    one row per cell of `cell` m, with the highest voxel of the column as its top.
    """
    if point_step % 4 or any(o % 4 for o in offsets) or not data:
        return np.zeros((0, 3), dtype=np.int16)
    pts = np.frombuffer(bytes(data), dtype='<f4').reshape(-1, point_step // 4)
    x, y, z = (pts[:, o // 4].astype(np.float64) for o in offsets)
    fx, fy, fyaw = frame
    c, s = math.cos(fyaw), math.sin(fyaw)
    mx, my = fx + c * x - s * y, fy + s * x + c * y
    ix, iy = np.round(mx / cell).astype(np.int64), np.round(my / cell).astype(np.int64)
    key = (ix << 32) + (iy & 0xFFFFFFFF)
    order = np.lexsort((z, key))           # by column, then height
    key, z = key[order], z[order]
    top = np.append(key[1:] != key[:-1], True) if len(key) else np.zeros(0, bool)
    out = np.stack([(ix[order][top] * cell * 100), (iy[order][top] * cell * 100),
                    z[top] * 100], axis=1)
    return np.clip(np.round(out), -32768, 32767).astype(np.int16)


def encode_png(img):
    ok, buf = cv2.imencode('.png', img, [cv2.IMWRITE_PNG_COMPRESSION, 3])
    if not ok:
        raise ValueError('PNG encoding failed')
    return buf.tobytes()


def compact_scan(ranges, range_min, range_max, max_points=360):
    """Ranges as centimetres (0 = no return), at most max_points of them.

    Returns (step, values): every step-th range was kept.
    """
    n = len(ranges)
    if n == 0:
        return 1, []
    step = max(1, int(math.ceil(n / max_points)))
    out = []
    for r in ranges[::step]:
        if math.isfinite(r) and range_min <= r <= range_max:
            out.append(int(round(r * 100.0)))
        else:
            out.append(0)
    return step, out


def thin_path(points, spacing=0.05):
    """Keep path points at least spacing apart (and always the last one)."""
    if not points:
        return []
    out = [points[0]]
    for p in points[1:-1]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= spacing - 1e-9:
            out.append(p)
    if len(points) > 1:
        out.append(points[-1])
    return [(round(x, 3), round(y, 3)) for x, y in out]


def clamp(value, low, high):
    return max(low, min(high, value))


REVERSE_TURN = 0.15     # stick travel back (0-1) from which turns are flipped


def drive_command(x, z, scale, max_linear, reverse_ratio, max_angular):
    """Joystick (x forward, z left turn, each -1..1) to (linear, angular) velocities.

    scale (0-1) is the UI's speed setting. Reverse is reverse_ratio of the forward
    speed: nothing sees low obstacles behind the robot. Reversing, the turn is flipped,
    like a car: stick back-left takes the robot's tail to the left (the owner found it
    swinging right). Only past REVERSE_TURN back, so a spin with the thumb slightly
    below the middle does not change direction.
    """
    x = clamp(float(x), -1.0, 1.0)
    z = clamp(float(z), -1.0, 1.0)
    scale = clamp(float(scale), 0.0, 1.0)
    linear = x * max_linear * scale * (1.0 if x >= 0.0 else reverse_ratio)
    angular = z * max_angular * max(scale, 0.5)
    if x < -REVERSE_TURN:
        angular = -angular
    return linear, angular


def strafe_command(y, scale, max_lateral):
    """Joystick sideways (y left, -1..1) to a sideways velocity (mecanum wheels).

    Slow on purpose: nothing sees low obstacles at the robot's sides.
    """
    return clamp(float(y), -1.0, 1.0) * max_lateral * clamp(float(scale), 0.0, 1.0)


def jpeg_from_cdr(buf):
    """Return the data field of a serialized sensor_msgs/CompressedImage (CDR).

    Taking the topic raw skips rclpy's conversion of every frame (~200 KB at
    15 fps) into Python objects.
    """
    little = buf[1] == 1
    u32 = struct.Struct('<I' if little else '>I').unpack_from
    off = 4 + 8                          # encapsulation header, stamp
    for _ in range(2):                   # frame_id, format: strings
        n = u32(buf, off)[0]
        off += 4 + n
        off += (-(off - 4)) % 4          # CDR aligns from the end of the header
    n = u32(buf, off)[0]
    return bytes(buf[off + 4:off + 4 + n])


AUD = b'\x00\x00\x00\x01\x09'   # H.264 access unit delimiter (x264 aud=1)


def split_access_units(buf):
    """Split an H.264 byte stream at its delimiters: (complete access units, rest).

    Each access unit (one frame) starts with AUD; the last one is complete only
    once the next one starts, so it stays in the rest.
    """
    start = buf.find(AUD)
    if start < 0:
        return [], buf
    units = []
    while True:
        nxt = buf.find(AUD, start + len(AUD))
        if nxt < 0:
            return units, buf[start:]
        units.append(buf[start:nxt])
        start = nxt


def is_keyframe(unit):
    """Whether an H.264 access unit holds an IDR slice (a page can start there)."""
    i = unit.find(b'\x00\x00\x01')
    while 0 <= i < len(unit) - 3:
        if unit[i + 3] & 0x1f == 5:
            return True
        i = unit.find(b'\x00\x00\x01', i + 3)
    return False


def _mulaw_table():
    """Return G.711 mu-law codes for every 16-bit sample, indexed by its uint16 view."""
    x = np.arange(65536, dtype=np.uint16).view(np.int16).astype(np.int32)
    sign = (x < 0).astype(np.int32) << 7
    mag = np.minimum(np.abs(x), 32635) + 0x84
    exp = np.floor(np.log2(mag)).astype(np.int32) - 7
    mant = (mag >> (exp + 3)) & 0x0F
    return (~(sign | (exp << 4) | mant) & 0xFF).astype(np.uint8)


MULAW = _mulaw_table()


def mulaw_encode(pcm):
    """Return 16-bit little-endian PCM bytes as 8-bit mu-law bytes (half the size)."""
    return MULAW[np.frombuffer(pcm, dtype='<u2')].tobytes()


def mulaw_decode(codes):
    """Return mu-law bytes as int16 samples (the page does the same in app.js)."""
    u = ~np.frombuffer(codes, dtype=np.uint8).astype(np.int32) & 0xFF
    exp, mant = (u >> 4) & 7, u & 0x0F
    x = (((mant << 3) + 0x84) << exp) - 0x84
    return np.where(u & 0x80, -x, x).astype(np.int16)
