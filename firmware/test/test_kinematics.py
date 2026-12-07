"""The firmware's kinematics (main/kinematics.c), run on the desktop.

Needs a C compiler (cc); run from the repo root: python3 -m pytest firmware/test
Wheels in the firmware's order: M1 left front, M2 left rear, M3 right front, M4 right rear.
"""

import os
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
MAIN = os.path.join(os.path.dirname(HERE), 'main')
K = 0.126          # RAINBOW_MECANUM_K_MM
HALF_TRACK = 0.115  # RAINBOW_HALF_TRACK_MM
MAX = 1.0          # RAINBOW_MAX_WHEEL_SPEED_MM_S


@pytest.fixture(scope='module')
def driver(tmp_path_factory):
    exe = tmp_path_factory.mktemp('kin') / 'driver'
    subprocess.run(['cc', '-O2', '-I', MAIN, os.path.join(HERE, 'kinematics_driver.c'),
                    os.path.join(MAIN, 'kinematics.c'), '-lm', '-o', str(exe)], check=True)
    return str(exe)


def run(driver, mecanum, lines):
    script = f'{int(mecanum)} {HALF_TRACK} {K} {MAX}\n' + ''.join(lines)
    out = subprocess.run([driver], input=script, capture_output=True, text=True, check=True)
    return [[float(x) for x in line.split()] for line in out.stdout.splitlines()]


def wheels(driver, mecanum, vx, vy, w):
    return run(driver, mecanum, [f'w {vx} {vy} {w}\n'])[0]


def body(driver, mecanum, d):
    return run(driver, mecanum, ['b ' + ' '.join(str(x) for x in d) + '\n'])[0]


def test_mecanum_forward_turns_all_wheels_forward(driver):
    assert wheels(driver, True, 0.2, 0, 0) == pytest.approx([0.2] * 4)


def test_mecanum_strafe_left(driver):
    # left front and right rear backward, left rear and right front forward
    assert wheels(driver, True, 0, 0.1, 0) == pytest.approx([-0.1, 0.1, 0.1, -0.1])


def test_mecanum_turn_left_in_place(driver):
    s = 1.0 * K
    assert wheels(driver, True, 0, 0, 1.0) == pytest.approx([-s, -s, s, s])


def test_over_the_limit_scales_all_wheels_together(driver):
    out = wheels(driver, True, 0.9, 0.3, 0)   # M2, M3 would be 1.2
    assert max(abs(x) for x in out) == pytest.approx(MAX)
    assert out == pytest.approx([0.6 / 1.2, 1.0, 1.0, 0.6 / 1.2])  # direction kept


def test_mecanum_odometry_inverts_the_command(driver):
    for vx, vy, w in [(0.2, 0, 0), (0, 0.1, 0), (0, 0, 1.0), (0.15, -0.05, 0.4)]:
        d = wheels(driver, True, vx, vy, w)   # travel in 1 s
        assert body(driver, True, d) == pytest.approx([vx, vy, w], abs=1e-5)


def test_skid_steer_ignores_vy_and_matches_the_old_firmware(driver):
    assert wheels(driver, False, 0.2, 0.1, 1.0) == pytest.approx(
        [0.2 - HALF_TRACK, 0.2 - HALF_TRACK, 0.2 + HALF_TRACK, 0.2 + HALF_TRACK])
    dx, dy, dth = body(driver, False, [0.1, 0.1, 0.3, 0.3])
    assert (dx, dy, dth) == pytest.approx((0.2, 0.0, 0.1 / HALF_TRACK))


REAR_SWAPPED = 'r -1 -1 1 1 0.065\n'   # the robot's rear pair on the wrong sides (2026-12-07)


def test_rear_swapped_strafe_uses_all_four_wheels(driver):
    out = run(driver, True, [REAR_SWAPPED, 'w 0 0.1 0\n'])[0]
    assert out == pytest.approx([-0.1, -0.1, 0.1, 0.1])


def test_rear_swapped_turn_is_mostly_the_front_pair(driver):
    out = run(driver, True, [REAR_SWAPPED, 'w 0 0 1.0\n'])[0]
    a, b = 0.065, K - 0.065
    assert out == pytest.approx([-(a + b), a - b, a + b, -(a - b)])


def test_rear_swapped_odometry_inverts_the_command(driver):
    for vx, vy, w in [(0.2, 0, 0), (0, 0.1, 0), (0, 0, 1.0), (0.15, -0.05, 0.4)]:
        d = run(driver, True, [REAR_SWAPPED, f'w {vx} {vy} {w}\n'])[0]
        line = 'b ' + ' '.join(str(x) for x in d) + '\n'
        assert run(driver, True, [REAR_SWAPPED, line])[0] == pytest.approx([vx, vy, w], abs=1e-4)
