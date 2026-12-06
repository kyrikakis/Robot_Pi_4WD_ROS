"""What the Hailo face recognition's save_face answered (no ROS, so it can be tested).

Its node does not use the codes in SaveGalleryItem.srv's comment: it answers 1
for all three "already known" cases and tells them apart only in the message
(hailo_tappas_ros2 face_recognition_node.py, add_face_callback):
  0 "Person added"
  1 "Similar embedding found with the same id ..."      this face, this name
  1 "Similar embedding found with different id ..."     this face, another name
  1 "The id exists with distant embedding(s) ..."       this name, another-looking face
  2 multiple faces, 3 no face (or none with the track id asked for), 4 error

save_face takes the tracker's track_id of the face to save (Detection2D.id); 0 =
the only face in view, else 2.

append=true adds the face to an existing name, but with a face close to someone
else's it renames that person: use it only after 'distant' (embeddings_gallery.py
append_new_item).
"""

import math


def save_outcome(result, message):
    """'added', 'same', 'other_name', 'distant', 'many', 'none' or 'error'."""
    text = (message or '').lower()
    if result == 0:
        return 'added'
    if result == 1:
        if 'distant' in text:
            return 'distant'
        if 'different id' in text:
            return 'other_name'
        return 'same'
    return {2: 'many', 3: 'none'}.get(result, 'error')


def detection_count(raw):
    """Detections in a serialized vision_msgs/Detection2DArray (CDR), or None if unreadable.

    The Hailo publishes one array per camera frame (15 Hz), nearly always empty;
    counting from the bytes skips decoding those. Layout: 4-byte encapsulation
    header (byte 1: 1 little-endian, 0 big-endian), stamp (sec, nanosec: 8 bytes),
    frame_id (uint32 length with the NUL, the bytes), padding to 4 within the body,
    then the detections' uint32 count.
    """
    if len(raw) < 16 or raw[1] not in (0, 1):
        return None
    order = 'little' if raw[1] == 1 else 'big'
    length = int.from_bytes(raw[12:16], order)
    offset = 16 + length
    offset += -(offset - 4) % 4
    if offset + 4 > len(raw):
        return None
    return int.from_bytes(raw[offset:offset + 4], order)


class Roster:
    """Who the robot is getting to know, and who else is in view (no ROS, for tests).

    Faces come from the Hailo's tracker: each has a track id (Detection2D.id) that
    lasts while the face stays in view; a face out of view for ~0.5 s comes back with
    a new id. When the brain asks a stranger their name it starts an exchange with
    one face, the partner: save_face is then sent with the partner's track id, so the
    face saved is theirs even with others in view, and someone coming into view is
    announced once ('joined') instead of interrupting with a face_unknown of their own.

    frame() takes [(track_id, name, x, y, area)] per camera frame: name '' for a face
    it does not know, x, y the box centre and area its size (normalized image units).
    Not thread safe: the brain holds a lock around it.
    """

    def __init__(self, join_after=1.0, adopt_within=3.0, adopt_dist=0.3, gone_after=20.0):
        self.join_after = join_after        # in view this long before announced (s)
        self.adopt_within = adopt_within    # the partner's new id: within this long ...
        self.adopt_dist = adopt_dist        # ... and this close to where they were
        self.gone_after = gone_after        # partner out of view this long: exchange over
        self.faces = {}             # track id -> {name, x, y, area, first, last}
        self.now = None
        self.partner = None         # the partner's current track id, None = no exchange
        self.partner_at = None      # where and when the partner was last seen
        self.others = set()         # ids seen beside the partner (never adopted as them)
        self.announced_names = set()
        self.announced_unknown = 0

    @property
    def active(self):
        return self.partner is not None

    def in_view(self, within=0.5):
        return {tid: f for tid, f in self.faces.items() if self.now - f['last'] < within}

    def frame(self, now, faces):
        """One camera frame's faces; returns the people who joined: [name or '']."""
        self.now = now
        for tid, name, x, y, area in faces:
            face = self.faces.get(tid)
            if face is None:
                face = self.faces[tid] = {'first': now}
            face.update(name=name, x=x, y=y, area=area, last=now)
        for tid in [t for t, f in self.faces.items() if now - f['last'] > 10.0]:
            del self.faces[tid]
        if not self.active:
            return []
        view = self.in_view()
        if self.partner in view:
            f = view[self.partner]
            self.partner_at = (f['x'], f['y'], now, f['name'])
        else:
            self._adopt(view)
        if self.partner not in view and now - self.partner_at[2] > self.gone_after:
            self.end()
            return []
        self.others.update(t for t in view if t != self.partner)
        return self._joined(view)

    def _adopt(self, view):
        """The partner's id is gone: a face that just appeared where they were is them."""
        px, py, seen, name = self.partner_at
        if self.now - seen > self.adopt_within:
            return
        candidates = [(math.hypot(f['x'] - px, f['y'] - py), tid) for tid, f in view.items()
                      if tid not in self.others and f['name'] in ('', name)]
        if candidates:
            dist, tid = min(candidates)
            if dist <= self.adopt_dist:
                self.partner = tid

    def _joined(self, view):
        steady = [f for t, f in view.items()
                  if t != self.partner and self.now - f['first'] >= self.join_after]
        out = []
        for name in sorted({f['name'] for f in steady if f['name']} - self.announced_names):
            self.announced_names.add(name)
            out.append(name)
        unknown = sum(1 for f in steady if not f['name'])
        # By count: someone's id changing (out of view a moment) is no newcomer
        out += [''] * max(0, unknown - self.announced_unknown)
        self.announced_unknown = max(self.announced_unknown, unknown)
        return out

    def start(self):
        """Start an exchange with the largest (closest) unknown face in view; returns
        (its track id, names of the others in view, how many others are unknown), or
        None without an unknown face."""
        view = self.in_view()
        unknown = [(f['area'], tid) for tid, f in view.items() if not f['name']]
        if not unknown:
            return None
        self._set_partner(max(unknown)[1], view)
        return self.partner, sorted(self.announced_names), self.announced_unknown

    def _set_partner(self, tid, view):
        """tid is the partner now; everyone else in view is known to be here."""
        f = view[tid]
        old = self.partner
        self.partner = tid
        self.partner_at = (f['x'], f['y'], self.now, f['name'])
        self.others = {t for t in view if t != tid}
        others = [view[t] for t in self.others]
        if old is not None and old != tid:
            self.others.add(old)        # never adopted back as the new partner
        self.announced_names = {o['name'] for o in others if o['name']}
        self.announced_unknown = sum(1 for o in others if not o['name'])

    def switch(self):
        """Turn to someone else in view (an unknown face first, then the largest);
        returns their track id, or None if nobody else is in view."""
        view = self.in_view()
        rest = [(not f['name'], f['area'], tid) for tid, f in view.items()
                if tid != self.partner]
        if not rest:
            return None
        self._set_partner(max(rest)[2], view)
        return self.partner

    def next_unknown(self):
        """The partner is saved: start with another unknown face in view; its track id,
        or None (the exchange goes on with the partner)."""
        view = self.in_view()
        rest = [(f['area'], tid) for tid, f in view.items()
                if tid != self.partner and not f['name']]
        if not rest:
            return None
        self._set_partner(max(rest)[1], view)
        return self.partner

    def end(self):
        self.partner = self.partner_at = None
        self.others = set()
        self.announced_names = set()
        self.announced_unknown = 0

    def save_target(self):
        """(track id, name) of the face to save: the partner's; with no exchange the
        largest face when several are in view; (0, '') = the only face in view."""
        view = self.in_view(within=1.0)
        if self.partner is not None:
            f = view.get(self.partner) or self.faces.get(self.partner) or {}
            return self.partner, f.get('name', '')
        if len(view) > 1:
            tid = max(view, key=lambda t: view[t]['area'])
            return tid, view[tid]['name']
        return 0, ''

    def name_of(self, tid):
        return (self.faces.get(tid) or {}).get('name', '')


def framed(box, centred=True, margin=0.03, off_x=0.15, off_y=0.2):
    """The whole face is in the picture (its box clear of every edge by margin), and
    with centred near the middle too (the tracker has turned to it). box: (x, y, w, h)
    in normalized image units, x, y its centre. A face cut by an edge gives a poor
    embedding: saved, it matched the person badly later."""
    x, y, w, h = box[:4]
    whole = (x - w / 2 >= margin and x + w / 2 <= 1 - margin
             and y - h / 2 >= margin and y + h / 2 <= 1 - margin)
    if not whole or not centred:
        return whole
    return abs(x - 0.5) <= off_x and abs(y - 0.5) <= off_y
