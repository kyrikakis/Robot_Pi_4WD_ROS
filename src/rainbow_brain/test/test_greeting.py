"""Tests for when the head turns to someone: python3 -m pytest src/rainbow_brain/test."""

from rainbow_brain.greeting import Attention


def run(a, seconds, start=0.0, seen=True, idle=True, enabled=True, busy_head=False, step=0.1):
    """Frames every step s; returns [(time, change)]."""
    out = []
    for i in range(int(round(seconds / step))):
        t = round(start + i * step, 6)     # no drift from adding 0.1 again and again
        if seen:
            a.seen(t)
        change = a.update(t, idle, enabled, busy_head)
        if change:
            out.append((round(t, 1), change))
    return out


def test_walks_in_looked_at_after_1_s_for_20_s():
    a = Attention()
    assert run(a, 30.0) == [(1.0, 'start'), (21.0, 'end')]


def test_one_look_per_presence():
    a = Attention()
    run(a, 30.0)                                    # looked at once, still there
    assert run(a, 60.0, start=30.0) == []
    # Leaves for 15 s (more than gone_after), comes back: a new look
    run(a, 15.0, start=90.0, seen=False)
    assert run(a, 3.0, start=105.0) == [(106.0, 'start')]


def test_a_short_gap_is_the_same_presence():
    a = Attention()
    run(a, 25.0)
    run(a, 5.0, start=25.0, seen=False)             # out of view 5 s only
    assert run(a, 5.0, start=30.0) == []


def test_not_while_driving_off_or_head_busy():
    for kwargs in ({'idle': False}, {'enabled': False}, {'busy_head': True}):
        a = Attention()
        assert run(a, 10.0, **kwargs) == []


def test_a_drive_ends_the_look():
    a = Attention()
    run(a, 5.0)                                     # looking since 1 s
    assert run(a, 1.0, start=5.0, idle=False)[0] == (5.0, 'end')


def test_switched_off_ends_the_look():
    a = Attention()
    run(a, 5.0)
    assert run(a, 1.0, start=5.0, enabled=False)[0] == (5.0, 'end')


def test_asked_to_watch_for_people_looks_again_at_once():
    a = Attention()
    run(a, 30.0)                                    # looked at, still there
    assert run(a, 10.0, start=30.0) == []
    a.rearm()                                       # "watch for people"
    assert run(a, 1.0, start=40.0)[0] == (40.0, 'start')


def test_a_conversation_extends_the_look():
    a = Attention()
    run(a, 5.0)                                     # looking since 1 s
    a.extend(5.0, 45.0)
    assert run(a, 60.0, start=5.0) == [(50.0, 'end')]


def test_stop_watching_ends_the_look_for_this_presence():
    a = Attention()
    assert run(a, 2.0) == [(1.0, 'start')]
    a.rearm()                                       # greeting switched on again meanwhile
    a.release()                                     # "stop watching"
    assert run(a, 30.0, start=2.0) == []            # still in view: not followed again
    assert run(a, 12.0, start=32.0, seen=False) == []
    assert run(a, 2.0, start=44.0) == [(45.0, 'start')]   # a new presence: looked at


def test_stop_holds_looks_until_the_next_call():
    a = Attention()
    assert run(a, 0.5, busy_head=True) == []        # tracking on request: no look of its own
    a.dismiss()                                     # "stop"
    assert run(a, 20.0, start=0.5) == []            # still in view, head free: not followed
    assert run(a, 12.0, start=20.5, seen=False) == []
    assert run(a, 5.0, start=32.5) == []            # came back later: still held
    a.resume()                                      # "hey Rainbow" (spoken to again)
    assert run(a, 1.0, start=37.5) == [(37.5, 'start')]   # looks are allowed again


def test_called_looks_at_whoever_is_in_view_even_with_greeting_off():
    a = Attention()
    run(a, 0.5, enabled=False)
    assert a.call(0.5)                              # the wake word, someone in view
    assert run(a, 10.0, start=0.6, enabled=False) == []     # not ended by greeting off
    assert run(a, 11.0, start=10.6, enabled=False) == [(20.5, 'end')]


def test_called_after_a_stop_looks_again():
    a = Attention()
    run(a, 2.0)
    a.dismiss()                                     # "stop"
    assert run(a, 5.0, start=2.0) == []
    assert a.call(7.0)                              # "hey Rainbow": a fresh request


def test_called_with_nobody_in_view_does_nothing():
    a = Attention()
    assert not a.call(0.0)
    run(a, 1.0, seen=True)
    assert not a.call(5.0)                          # last seen 4 s ago
