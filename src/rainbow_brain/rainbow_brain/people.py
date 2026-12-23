"""Who the robot has met and when (no ROS, so it can be tested).

One entry per name face recognition gives, kept on the data volume
(/data/rainbow/people.yaml) so restarts and the agent reconnecting do not make the
robot greet everyone again: first seen, last seen, when the current visit started
after the one before (previous), last greeted, visits. A visit is time in view with
no gap of visit_gap_s or more. Times are wall clock (epoch seconds): the agent says
them in its own time zone. A name is greeted at most once per greet_gap_s (the
owner's choice: 1 h, 2026-12-06).
"""

import os
import threading
import time

import yaml


class People:

    def __init__(self, path, greet_gap_s=3600.0, visit_gap_s=600.0, save_every_s=60.0,
                 clock=time.time):
        self.path = path
        self.greet_gap = greet_gap_s
        self.visit_gap = visit_gap_s
        self.save_every = save_every_s
        self.clock = clock
        self.people = {}
        self.saved_at = 0.0
        self.dirty = False
        self.lock = threading.RLock()     # seen() runs on the camera thread
        try:
            with open(path) as f:
                data = yaml.safe_load(f) or {}
            self.people = {str(k): dict(v) for k, v in data.items() if isinstance(v, dict)}
        except (OSError, yaml.YAMLError):
            pass

    def seen(self, name):
        """name is in view now (called every frame)."""
        with self.lock:
            now = self.clock()
            p = self.people.setdefault(name, {'first_seen': now, 'visits': 0})
            last = p.get('last_seen')
            new_visit = last is None or now - last >= self.visit_gap
            if new_visit:
                p['previous'] = last        # the end of the visit before this one
                p['visits'] = p.get('visits', 0) + 1
            p['last_seen'] = now
            self.dirty = True
            if new_visit or now - self.saved_at >= self.save_every:
                self.save()                 # a new visit: written at once

    def should_greet(self, name):
        last = self.people.get(name, {}).get('last_greeted')
        return last is None or self.clock() - last >= self.greet_gap

    def greeted(self, name):
        with self.lock:
            self.people.setdefault(name, {'first_seen': self.clock(), 'visits': 1})
            self.people[name]['last_greeted'] = self.clock()
            self.dirty = True
            self.save()

    def info(self, name):
        """What the agent is told: {previous, last_greeted, visits}; previous is when
        they were last here before this visit (None: the first time)."""
        p = self.people.get(name, {})
        return {'previous': p.get('previous'), 'last_greeted': p.get('last_greeted'),
                'visits': p.get('visits', 0)}

    def names(self):
        """The people it knows, sorted (whose faces were saved and seen)."""
        with self.lock:
            return sorted(self.people)

    def forget(self, name):
        with self.lock:
            if self.people.pop(name, None) is not None:
                self.dirty = True
                self.save()

    def save(self):
        with self.lock:
            if not self.dirty:
                return
            self.saved_at = self.clock()
            self.dirty = False
            try:
                os.makedirs(os.path.dirname(self.path), exist_ok=True)
                tmp = self.path + '.tmp'
                with open(tmp, 'w') as f:
                    yaml.safe_dump(self.people, f, sort_keys=True)
                os.replace(tmp, self.path)
            except OSError:
                self.dirty = True
