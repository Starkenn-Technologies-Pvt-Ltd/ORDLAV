# -*- coding: utf-8 -*-
"""
Frame stitching: keep one object per real target across radar frames.

The radar's tracker hands out a new track ID when it loses a target for a few
frames, and a moving target can come back as several tracks in one frame.
On the bench (Orion v0.5, static scene) about half of all new track IDs were
the same object reborn 3-12 frames later within 0.05-0.5 m of where it was
lost. On the road a fast car showed as 5-6 objects: a car reflects from
several places along its 4-5 m length, and the radar's velocity for it is
wrong once the relative speed passes the Doppler limit (+-15.17 m/s on Orion
v0.5), so anything that predicts with that velocity loses it.

Each frame this module:
  1. merges tracks in the same frame that belong to one target: within
     ``merge_m`` of each other and moving alike (|dv| < ``merge_dv_mps``),
     or inside one vehicle-sized box (``vehicle_length_m`` along the range,
     ``vehicle_width_m`` across) and moving alike within ``vehicle_dv_mps``;
  2. predicts every stitched object forward with its velocity measured from
     its own positions over the last frames, not the radar's Doppler-based
     velocity, which wraps for fast targets. An object too young for that is
     searched for around its last position, as far along the range as a
     target at ``max_rel_speed_mps`` could have moved;
  3. matches measurements to objects, first by the radar's track ID, then by
     the nearest prediction inside the gate (longer along the range, by half
     a vehicle, because the reflection point wanders along the car);
  4. smooths the matched position and velocity;
  5. coasts unmatched objects for up to ``coast_frames`` frames (flagged
     ``coasting``), folds objects that end up on the same vehicle into the
     older one, and starts new objects for measurements nothing claimed.

Coordinates follow the visualizer: lateral (right +), range (ahead +), m and
m/s. Pure Python, no Qt, so it can be tested and run offline on captures.
"""

import math

FRAME_PERIOD_S = 0.08   # Orion v0.5 runs at 12.5 frames/s
HISTORY = 8             # measured positions kept per object for its velocity
MIN_HISTORY = 3         # positions needed before the measured velocity is used


def _wrap(v, vmax):
    if vmax <= 0:
        return v
    return (v + vmax) % (2.0 * vmax) - vmax


def _speed(m):
    return math.hypot(m['v_lateral'], m['v_range'])


class _Obj:
    __slots__ = ('sid', 'lat', 'rng', 'v_lat', 'v_rng', 'sx', 'sy',
                 'fw_ids', 'age', 'hits', 'missed', 'hist', 'v_measured')

    def __init__(self, sid, m, frame):
        self.sid = sid
        self.lat, self.rng, self.v_lat, self.v_rng = m['lateral'], m['range'], m['v_lateral'], m['v_range']
        self.sx, self.sy = m['size_x'], m['size_y']
        self.fw_ids = set(m['fw_ids'])
        self.age, self.hits, self.missed = 1, 1, 0
        self.hist = [(frame, m['lateral'], m['range'])]
        self.v_measured = False


def _slope(hist, dt):
    """Least-squares velocity (lateral, range) in m/s from (frame, lat, rng)."""
    n = len(hist)
    t = [h[0] * dt for h in hist]
    tm = sum(t) / n
    den = sum((x - tm) ** 2 for x in t)
    if den <= 0:
        return None
    lm = sum(h[1] for h in hist) / n
    rm = sum(h[2] for h in hist) / n
    return (sum((t[i] - tm) * (hist[i][1] - lm) for i in range(n)) / den,
            sum((t[i] - tm) * (hist[i][2] - rm) for i in range(n)) / den)


class Stitcher:
    def __init__(self, gate_m=1.0, merge_m=0.8, merge_dv_mps=1.0, coast_frames=10,
                 alpha=0.6, frame_period_s=FRAME_PERIOD_S, vehicle_length_m=4.5,
                 vehicle_width_m=1.5, vehicle_dv_mps=2.0, vmax_mps=0.0,
                 max_rel_speed_mps=40.0, vehicle_min_speed_mps=1.5):
        self.gate_m = gate_m
        self.merge_m = merge_m
        self.merge_dv_mps = merge_dv_mps
        self.coast_frames = coast_frames
        self.alpha = alpha
        self.dt = frame_period_s
        self.vehicle_length_m = vehicle_length_m
        self.vehicle_width_m = vehicle_width_m
        self.vehicle_dv_mps = vehicle_dv_mps
        self.vmax = vmax_mps
        self.max_rel_speed = max_rel_speed_mps
        self.vehicle_min_speed_mps = vehicle_min_speed_mps
        self.reset()

    def reset(self):
        self.objects = []
        self._next_id = 1
        self._frame = 0
        # Counters for the stats card and offline evaluation
        self.merged = 0          # same-frame tracks or objects folded into another
        self.rebirths = 0        # new radar IDs matched to an existing object

    # ── helpers ──────────────────────────────────────────────────────────
    def _dv(self, a_lat, a_rng, b_lat, b_rng):
        """Velocity difference, with the range part compared modulo the
        radar's Doppler wrap (two returns off one fast car may wrap alike or
        not, depending on where they sit in the Doppler bin)."""
        return math.hypot(a_lat - b_lat, _wrap(a_rng - b_rng, self.vmax))

    def _same_target(self, a_lat, a_rng, b_lat, b_rng, dv, speed):
        """speed: relative speed of the pair (m/s). The vehicle box applies
        only to targets moving relative to the radar: on a bench, with radar
        and targets still, two bottles 2 m apart must stay two objects."""
        d = math.hypot(a_lat - b_lat, a_rng - b_rng)
        if d < self.merge_m and dv < self.merge_dv_mps:
            return True
        return (speed >= self.vehicle_min_speed_mps
                and abs(a_lat - b_lat) <= self.vehicle_width_m
                and abs(a_rng - b_rng) <= self.vehicle_length_m
                and dv < self.vehicle_dv_mps)

    # ── step 1: same-frame merge ─────────────────────────────────────────
    def _merge(self, tracks):
        groups = []
        for t in tracks:
            for g in groups:
                if any(self._same_target(t['lateral'], t['range'], u['lateral'], u['range'],
                                         self._dv(t['v_lateral'], t['v_range'],
                                                  u['v_lateral'], u['v_range']),
                                         max(_speed(t), _speed(u)))
                       for u in g):
                    g.append(t)
                    break
            else:
                groups.append([t])
        out = []
        for g in groups:
            n = len(g)
            self.merged += n - 1
            out.append({
                'lateral': sum(t['lateral'] for t in g) / n,
                'range': sum(t['range'] for t in g) / n,
                'v_lateral': sum(t['v_lateral'] for t in g) / n,
                'v_range': sum(t['v_range'] for t in g) / n,
                'size_x': max(max(t['size_x'] for t in g),
                              max(t['lateral'] for t in g) - min(t['lateral'] for t in g)),
                'size_y': max(max(t['size_y'] for t in g),
                              max(t['range'] for t in g) - min(t['range'] for t in g)),
                'fw_ids': [t['id'] for t in g if t['id'] is not None],
            })
        return out

    # ── gating ───────────────────────────────────────────────────────────
    def _gate_distance(self, o, m):
        """Normalised distance (<= 1 inside the gate) from object to measurement."""
        lat_gate = self.gate_m * (1.0 + 0.25 * o.missed)
        dlat = m['lateral'] - o.lat
        if o.v_measured:
            rng_gate = lat_gate + 0.5 * self.vehicle_length_m
            drng = m['range'] - o.rng
        else:
            # Velocity not known yet: search around the last measured
            # position, as far as the fastest plausible target could go.
            _, last_lat, last_rng = o.hist[-1]
            dlat = m['lateral'] - last_lat
            drng = m['range'] - last_rng
            rng_gate = lat_gate + 0.5 * self.vehicle_length_m + \
                self.max_rel_speed * self.dt * (o.missed + 1)
        return math.hypot(dlat / lat_gate, drng / rng_gate)

    # ── steps 2-5 ────────────────────────────────────────────────────────
    def update(self, tracks):
        """tracks: dicts with lateral, range, v_lateral, v_range, id, size_x,
        size_y. Returns the stitched objects as dicts of the same shape plus
        id (stitched), fw_ids, age, coasting."""
        self._frame += 1
        meas = self._merge(tracks)

        for o in self.objects:                       # predict
            o.lat += o.v_lat * self.dt
            o.rng += o.v_rng * self.dt

        free_objs = set(range(len(self.objects)))
        free_meas = set(range(len(meas)))
        pairs = []

        # a) the radar kept its track ID: trust it
        for mi in list(free_meas):
            ids = set(meas[mi]['fw_ids'])
            for oi in list(free_objs):
                if ids & self.objects[oi].fw_ids:
                    pairs.append((oi, mi))
                    free_objs.discard(oi)
                    free_meas.discard(mi)
                    break

        # b) nearest prediction inside the gate, closest pairs first
        cand = []
        for oi in free_objs:
            o = self.objects[oi]
            for mi in free_meas:
                d = self._gate_distance(o, meas[mi])
                if d <= 1.0:
                    cand.append((d, oi, mi))
        for d, oi, mi in sorted(cand):
            if oi in free_objs and mi in free_meas:
                pairs.append((oi, mi))
                free_objs.discard(oi)
                free_meas.discard(mi)
                if meas[mi]['fw_ids'] and not (set(meas[mi]['fw_ids']) & self.objects[oi].fw_ids):
                    self.rebirths += 1

        a = self.alpha
        for oi, mi in pairs:                         # correct
            o, m = self.objects[oi], meas[mi]
            o.hist.append((self._frame, m['lateral'], m['range']))
            del o.hist[:-HISTORY]
            o.lat += a * (m['lateral'] - o.lat)
            o.rng += a * (m['range'] - o.rng)
            v = _slope(o.hist, self.dt) if len(o.hist) >= MIN_HISTORY else None
            if v is not None:
                if not o.v_measured:
                    o.v_lat, o.v_rng = v      # first measured velocity replaces the radar's
                    o.v_measured = True
                else:
                    o.v_lat += a * (v[0] - o.v_lat)
                    o.v_rng += a * (v[1] - o.v_rng)
            else:
                o.v_lat += a * (m['v_lateral'] - o.v_lat)
                o.v_rng += a * (m['v_range'] - o.v_rng)
            o.sx, o.sy = m['size_x'], m['size_y']
            if m['fw_ids']:
                o.fw_ids = set(m['fw_ids'])
            o.age += 1
            o.hits += 1
            o.missed = 0

        keep = []
        for oi, o in enumerate(self.objects):        # coast or drop
            if oi in free_objs:
                o.missed += 1
                o.age += 1
                if o.missed > self.coast_frames:
                    continue
            keep.append(o)
        self.objects = keep

        for mi in sorted(free_meas):                 # births
            m = meas[mi]
            # A leftover return on a vehicle an object already covers, moving
            # with it, is a second return off the same target: absorb it.
            # Once an object's velocity is measured from its positions, the
            # leftover's own (possibly wrapped) radar velocity is not compared.
            if any(o.missed == 0 and self._absorbs(o, m) for o in self.objects):
                self.merged += 1
                continue
            self.objects.append(_Obj(self._next_id, m, self._frame))
            self._next_id += 1

        self._fold_duplicates()

        return [{
            'lateral': o.lat, 'range': o.rng, 'v_lateral': o.v_lat, 'v_range': o.v_rng,
            'id': o.sid, 'fw_ids': sorted(o.fw_ids, key=str), 'size_x': o.sx, 'size_y': o.sy,
            'age': o.age, 'coasting': o.missed > 0, 'v_measured': o.v_measured,
        } for o in self.objects]

    def _absorbs(self, o, m):
        """Is leftover measurement m a second return off matched object o?"""
        o_speed = math.hypot(o.v_lat, o.v_rng)
        if o.v_measured and o_speed >= self.vehicle_min_speed_mps and self._near_box(m, o):
            return True
        if math.hypot(m['lateral'] - o.lat, m['range'] - o.rng) <= self.gate_m and \
                self._dv(m['v_lateral'], m['v_range'], o.v_lat, o.v_rng) < self.merge_dv_mps:
            return True
        return self._same_target(m['lateral'], m['range'], o.lat, o.rng,
                                 self._dv(m['v_lateral'], m['v_range'], o.v_lat, o.v_rng),
                                 max(_speed(m), o_speed))

    def _near_box(self, m, o):
        return (abs(m['lateral'] - o.lat) <= self.vehicle_width_m
                and abs(m['range'] - o.rng) <= self.vehicle_length_m)

    def _fold_duplicates(self):
        """Two objects on one vehicle, both with measured velocities that
        agree: keep the older (lower ID), fold the other into it."""
        objs = sorted(self.objects, key=lambda o: o.sid)
        drop = set()
        for i, o in enumerate(objs):
            if id(o) in drop or not o.v_measured:
                continue
            for p in objs[i + 1:]:
                if id(p) in drop or not p.v_measured:
                    continue
                if self._same_target(o.lat, o.rng, p.lat, p.rng,
                                     math.hypot(o.v_lat - p.v_lat, o.v_rng - p.v_rng),
                                     max(math.hypot(o.v_lat, o.v_rng),
                                         math.hypot(p.v_lat, p.v_rng))):
                    o.fw_ids |= p.fw_ids
                    if p.missed < o.missed:
                        o.lat, o.rng, o.missed = p.lat, p.rng, p.missed
                    drop.add(id(p))
                    self.merged += 1
        if drop:
            self.objects = [o for o in self.objects if id(o) not in drop]
