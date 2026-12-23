"""Tests for the people record and framing: python3 -m pytest src/rainbow_brain/test."""

from rainbow_brain.faces import framed
from rainbow_brain.people import People


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def test_greeted_once_an_hour_across_restarts(tmp_path):
    clock = Clock()
    path = str(tmp_path / 'people.yaml')
    people = People(path, greet_gap_s=3600, clock=clock)
    people.seen('Stefanos')
    assert people.should_greet('Stefanos')
    people.greeted('Stefanos')
    clock.t += 600
    assert not People(path, clock=clock).should_greet('Stefanos')   # after a restart
    clock.t += 3000
    assert People(path, clock=clock).should_greet('Stefanos')


def test_visits_and_when_they_were_last_here(tmp_path):
    clock = Clock()
    people = People(str(tmp_path / 'p.yaml'), visit_gap_s=600, clock=clock)
    people.seen('Mia')
    assert people.info('Mia') == {'previous': None, 'last_greeted': None, 'visits': 1}
    clock.t += 300
    people.seen('Mia')                  # the same visit
    assert people.info('Mia')['visits'] == 1
    left = clock.t
    clock.t += 7200
    people.seen('Mia')                  # back after two hours
    assert people.info('Mia') == {'previous': left, 'last_greeted': None, 'visits': 2}


def test_last_seen_is_saved_now_and_then(tmp_path):
    clock = Clock()
    path = str(tmp_path / 'p.yaml')
    people = People(path, save_every_s=60, clock=clock)
    people.seen('Mia')
    clock.t += 30
    people.seen('Mia')
    assert People(path, clock=clock).people['Mia']['last_seen'] == 1000.0
    clock.t += 40
    people.seen('Mia')
    assert People(path, clock=clock).people['Mia']['last_seen'] == 1070.0


def test_forget(tmp_path):
    path = str(tmp_path / 'p.yaml')
    people = People(path)
    people.greeted('Mia')
    people.forget('Mia')
    assert 'Mia' not in People(path).people


def test_framed():
    assert framed((0.5, 0.5, 0.2, 0.3))
    assert not framed((0.5, 0.1, 0.2, 0.3))                 # cut by the top edge
    assert framed((0.75, 0.5, 0.2, 0.3), centred=False)      # whole, off to the side
    assert not framed((0.75, 0.5, 0.2, 0.3))                 # not turned to yet
    assert not framed((0.5, 0.5, 0.2, 0.99), centred=False)  # too close: cut both ends


def test_names(tmp_path):
    people = People(str(tmp_path / 'people.yaml'), clock=Clock())
    people.seen('Stefanos')
    people.seen('Anna')
    assert people.names() == ['Anna', 'Stefanos']
    people.forget('Anna')
    assert people.names() == ['Stefanos']
