"""Tests of motor_load's counter handling, report and file."""

from rainbow_drivers.motor_load import (add_delta, counter_delta, drive_report, empty_totals,
                                        load_state, save_state)


def counters(driven, full=0, cut=0, cuts=0):
    """ESP counters with the same values on all four wheels."""
    return [driven] * 4 + [full] * 4 + [cut] * 4 + [cuts] * 4


def test_delta_since_last():
    assert counter_delta(counters(1000, 200), counters(3000, 500)) == counters(2000, 300)


def test_esp_restart_counts_everything_new():
    # counters went down: the ESP rebooted, so all it has now is new
    assert counter_delta(counters(5000, 900), counters(400, 0)) == counters(400, 0)
    assert counter_delta(None, counters(400, 10)) == counters(400, 10)


def test_totals_in_seconds():
    t = empty_totals()
    add_delta(t, counters(2500, 500, 1000, 1))
    add_delta(t, counters(500, 0, 0, 0))
    assert t['M3'] == {'driven_s': 3.0, 'full_s': 0.5, 'cut_s': 1.0, 'cuts': 1}


def test_report_warns_on_full_power_or_cuts():
    d = empty_totals()
    add_delta(d, counters(10000, 500))
    line, warn = drive_report(d, 20.0)
    assert 'M1 10.0 s, full 0.5 s (5 %)' in line and not warn
    add_delta(d, counters(0, 2000))
    assert drive_report(d, 20.0)[1]           # 25 % at full power
    d = empty_totals()
    add_delta(d, [1000] * 4 + [0] * 4 + [0, 0, 0, 2000] + [0, 0, 0, 1])
    line, warn = drive_report(d, 20.0)
    assert warn and 'M4 1.0 s, full 0.0 s (0 %), 1 stall cuts (2.0 s)' in line


def test_save_and_load(tmp_path):
    path = str(tmp_path / 'motor_load.yaml')
    t = empty_totals()
    add_delta(t, counters(12340, 560, 0, 0))
    save_state(path, t, '2026-12-01 10:00:00', counters(12340, 560))
    t2, since, last = load_state(path)
    assert t2 == t and since == '2026-12-01 10:00:00' and last == counters(12340, 560)


def test_missing_file_starts_fresh(tmp_path):
    t, since, last = load_state(str(tmp_path / 'none.yaml'))
    assert t == empty_totals() and last is None and since
