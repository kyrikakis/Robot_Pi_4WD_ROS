"""The firmware's stall guard (main/stall_guard.c), run on the desktop.

Needs a C compiler (cc); run from the repo root: python3 -m pytest firmware/test
"""

import os
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
MAIN = os.path.join(os.path.dirname(HERE), 'main')

# As motors_init() builds it from the defaults: 90 % of 200, 1 s, 0.02 m/s, 2 s rest.
CFG = '180 100 101 200\n'
TARGET = 6.4   # counts per 10 ms: 0.126 m/s, a spin at 1.1 rad/s


@pytest.fixture(scope='module')
def driver(tmp_path_factory):
    exe = tmp_path_factory.mktemp('stall') / 'driver'
    subprocess.run(['cc', '-O2', '-I', MAIN, os.path.join(HERE, 'stall_guard_driver.c'),
                    os.path.join(MAIN, 'stall_guard.c'), '-lm', '-o', str(exe)], check=True)
    return str(exe)


def run(driver, steps):
    script = CFG + ''.join(f'{t} {o} {m}\n' for t, o, m in steps)
    out = subprocess.run([driver], input=script, capture_output=True, text=True, check=True)
    return [int(x) for x in out.stdout.split()]


def test_stalled_wheel_is_cut_after_one_second_and_rests(driver):
    cut = run(driver, [(TARGET, 200, 0)] * 400)
    assert cut[:99] == [0] * 99          # 0.99 s at full power: still driven
    assert cut[99] == 1                  # 1 s: cut
    assert cut[100:300] == [1] * 200     # rests 2 s
    assert cut[300] == 0                 # then tries again


def test_turning_wheel_at_full_power_is_not_cut(driver):
    # Carpet: full power but the wheel turns at ~25 % of the target (11-28): not a stall.
    assert run(driver, [(TARGET, 200, 1.6)] * 500) == [0] * 500


def test_slow_creep_counts_as_stall(driver):
    # 0.5 counts per period (~0.01 m/s) at full power: below the 0.02 m/s minimum.
    cut = run(driver, [(TARGET, 200, 0.5)] * 101)
    assert cut[99] == 1


def test_moderate_output_never_cut(driver):
    assert run(driver, [(TARGET, 150, 0)] * 500) == [0] * 500


def test_zero_command_resets_at_once(driver):
    steps = [(TARGET, 200, 0)] * 100 + [(0, 0, 0)] + [(TARGET, 50, 6)]
    cut = run(driver, steps)
    assert cut[99] == 1 and cut[100] == 0 and cut[101] == 0


def test_reversed_command_resets_at_once(driver):
    steps = [(TARGET, 200, 0)] * 100 + [(-TARGET, -50, -6)]
    assert run(driver, steps)[-1] == 0


def test_full_power_interrupted_restarts_the_window(driver):
    steps = ([(TARGET, 200, 0)] * 90 + [(TARGET, 100, 0)]) * 3
    assert 1 not in run(driver, steps)


def test_reverse_stall_is_cut_too(driver):
    cut = run(driver, [(-TARGET, -200, 0)] * 101)
    assert cut[99] == 1
