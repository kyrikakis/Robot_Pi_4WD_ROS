"""The firmware's heat guard (main/stall_guard.c), run on the desktop.

Needs a C compiler (cc); run from the repo root: python3 -m pytest firmware/test
"""

import os
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
MAIN = os.path.join(os.path.dirname(HERE), 'main')

# As motors.c builds it from the defaults: 85 % of 200, 4 s budget, cools at 25 %.
CFG = '170 400 0.25\n'


@pytest.fixture(scope='module')
def driver(tmp_path_factory):
    exe = tmp_path_factory.mktemp('heat') / 'driver'
    subprocess.run(['cc', '-O2', '-I', MAIN, os.path.join(HERE, 'heat_guard_driver.c'),
                    os.path.join(MAIN, 'stall_guard.c'), '-lm', '-o', str(exe)], check=True)
    return str(exe)


def run(driver, outputs):
    script = CFG + ''.join(f'{o}\n' for o in outputs)
    out = subprocess.run([driver], input=script, capture_output=True, text=True, check=True)
    return [int(x) for x in out.stdout.split()]


def test_four_seconds_at_full_power_limits(driver):
    lim = run(driver, [200] * 400)
    assert lim[398] == 0 and lim[399] == 1


def test_limit_holds_until_half_cooled(driver):
    # Limited at 4 s; then 200 periods of heat to lose at 0.25 each: 800 periods (8 s).
    lim = run(driver, [200] * 400 + [100] * 900)
    assert lim[400 + 798] == 1
    assert lim[400 + 799] == 0


def test_short_bursts_with_rests_never_limit(driver):
    # 1 s at full power, 4 s easy: the heat drains fully between bursts.
    assert 1 not in run(driver, ([200] * 100 + [50] * 400) * 10)


def test_sustained_share_above_cool_ratio_limits(driver):
    # 1 s full, 2 s easy: +100, -50 per cycle: limited after ~8 cycles.
    lim = run(driver, ([200] * 100 + [50] * 200) * 12)
    assert 1 in lim


def test_negative_output_counts_too(driver):
    assert run(driver, [-200] * 400)[-1] == 1
