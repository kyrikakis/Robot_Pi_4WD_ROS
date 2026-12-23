"""Keeps the motors' load totals: how long each wheel ran, and at full power.

The ESP (our firmware) publishes /motor_load every 5 s: per wheel M1..M4 the
time it was driven, the time at or above 90 % power ("full", the stall guard's
threshold), the time the stall guard held it off and its number of cuts, all in
ms since the ESP booted. This node adds them up across ESP resets and its own
restarts, saves the totals to <data_dir>/motor_load.yaml (at most every
save_period_s, and after each drive) and logs one line per drive (a warning when
a wheel spent warn_full_pct or more of the drive at full power, or was cut).

The 310 motors wore out on the 65 mm wheels from long full-power stalls
(2026-11-29). After fitting new motors, delete the file to start from zero.

Parameters:
  data_dir         '/data/rainbow'
  save_period_s    60.0
  warn_full_pct    20.0
"""

import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray
import yaml

WHEELS = ('M1', 'M2', 'M3', 'M4')   # left front, left rear, right front, right rear
NAMES = ('driven_s', 'full_s', 'cut_s', 'cuts')
FIELDS = len(WHEELS) * len(NAMES)


def counter_delta(last, cur):
    """Return what the ESP's counters added since last (None: unknown).

    A counter going down means the ESP restarted: everything it has now is new.
    """
    if last is None or any(c < p for c, p in zip(cur, last)):
        return list(cur)
    return [c - p for c, p in zip(cur, last)]


def empty_totals():
    """Return zero totals for every wheel."""
    return {w: {n: 0.0 if n != 'cuts' else 0 for n in NAMES} for w in WHEELS}


def add_delta(totals, delta):
    """Add a counter delta (ms, ms, ms, count per wheel, ESP order) to totals."""
    n = len(WHEELS)
    for i, w in enumerate(WHEELS):
        totals[w]['driven_s'] += delta[i] / 1000.0
        totals[w]['full_s'] += delta[n + i] / 1000.0
        totals[w]['cut_s'] += delta[2 * n + i] / 1000.0
        totals[w]['cuts'] += delta[3 * n + i]


def drive_report(drive, warn_full_pct):
    """One line for a drive's totals, and whether it deserves a warning."""
    parts = []
    warn = False
    for w in WHEELS:
        d = drive[w]
        pct = 100.0 * d['full_s'] / d['driven_s'] if d['driven_s'] > 0 else 0.0
        part = f"{w} {d['driven_s']:.1f} s, full {d['full_s']:.1f} s ({pct:.0f} %)"
        if d['cuts']:
            part += f", {d['cuts']} stall cuts ({d['cut_s']:.1f} s)"
        parts.append(part)
        warn = warn or pct >= warn_full_pct or d['cuts'] > 0
    return 'drive: ' + '; '.join(parts), warn


def save_state(path, totals, since, esp_last):
    """Write totals atomically (a power cut must not leave half a file)."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    data = {'since': since, 'saved': time.strftime('%Y-%m-%d %H:%M:%S'),
            'wheels': {w: {n: round(v, 3) if n != 'cuts' else int(v)
                           for n, v in totals[w].items()} for w in WHEELS},
            'esp_last': list(esp_last) if esp_last is not None else None}
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def load_state(path):
    """Return (totals, since, esp_last) from the file, or fresh ones."""
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
        totals = empty_totals()
        for w in WHEELS:
            for n in NAMES:
                totals[w][n] = type(totals[w][n])(data['wheels'][w][n])
        esp_last = data.get('esp_last')
        if esp_last is not None and len(esp_last) != FIELDS:
            esp_last = None
        return totals, str(data['since']), esp_last
    except (OSError, yaml.YAMLError, AttributeError, KeyError, TypeError, ValueError):
        return empty_totals(), time.strftime('%Y-%m-%d %H:%M:%S'), None


class MotorLoad(Node):
    """Adds up /motor_load and logs each drive."""

    def __init__(self):
        super().__init__('motor_load')
        data_dir = self.declare_parameter('data_dir', '/data/rainbow').value
        self.save_period = self.declare_parameter('save_period_s', 60.0).value
        self.warn_full_pct = self.declare_parameter('warn_full_pct', 20.0).value
        self.path = os.path.join(data_dir, 'motor_load.yaml')
        # esp_last: the counters already in the totals. If the ESP kept running
        # while this node restarted, only what it added since is new.
        self.totals, self.since, self.last = load_state(self.path)
        self.dirty = False
        self.drive = None
        self.create_subscription(Int32MultiArray, 'motor_load', self.on_load,
                                 qos_profile_sensor_data)
        self.create_timer(self.save_period, self.save_if_dirty)

    def on_load(self, msg):
        cur = list(msg.data)
        if len(cur) != FIELDS:
            return
        delta = counter_delta(self.last, cur)
        self.last = cur
        driving = any(delta[:len(WHEELS)])
        if driving or any(delta):
            add_delta(self.totals, delta)
            self.dirty = True
        if driving:
            if self.drive is None:
                self.drive = empty_totals()
            add_delta(self.drive, delta)
        elif self.drive is not None:
            line, warn = drive_report(self.drive, self.warn_full_pct)
            (self.get_logger().warn if warn else self.get_logger().info)(line)
            self.drive = None
            self.save_if_dirty(force=True)

    def save_if_dirty(self, force=False):
        if not self.dirty and not force:
            return
        try:
            save_state(self.path, self.totals, self.since, self.last)
            self.dirty = False
        except OSError as e:
            self.get_logger().warning(f'cannot save {self.path}: {e}')


def main():
    rclpy.init()
    node = MotorLoad()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_if_dirty()
        node.destroy_node()
        rclpy.try_shutdown()
