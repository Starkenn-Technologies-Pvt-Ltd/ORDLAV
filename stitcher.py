# -*- coding: utf-8 -*-
"""
Frame stitching: keep one object per real target across radar frames.

The radar's tracker hands out a new track ID when it loses a target for a few
frames, and a moving target can come back as several tracks in one frame.
On the bench (Orion v0.5, static scene) about half of all new track IDs were
the same object reborn 3-12 frames later within 0.05-0.5 m of where it was
lost. The visualizer then shows one object as a string of different objects.

Each frame this module:
  1. merges tracks in the same frame that sit within ``merge_m`` of each other
     and move alike (|dv| < ``merge_dv_mps``) into one measurement;
  2. predicts every stitched object forward at constant velocity;
  3. matches measurements to objects, first by the radar's track ID, then by
     the nearest prediction inside a gate that widens while the object coasts;
  4. smooths the matched position and velocity;
  5. coasts unmatched objects for up to ``coast_frames`` frames (flagged
     ``coasting``) instead of dropping them, and starts new objects for
     measurements nothing claimed.

Coordinates follow the visualizer: lateral (right +), range (ahead +), m and
m/s. Pure Python, no Qt, so it can be tested and run offline on captures.
"""

import math

FRAME_PERIOD_S = 0.08   # Orion v0.5 runs at 12.5 frames/s


class _Obj:
    __slots__ = ('sid', 'lat', 'rng', 'v_lat', 'v_rng', 'sx', 'sy',
                 'fw_ids', 'age', 'hits', 'missed')

    def __init__(self, sid, m):
        self.sid = sid
        self.lat, self.rng, self.v_lat, self.v_rng = m['lateral'], m['range'], m['v_lateral'], m['v_range']
        self.sx, self.sy = m['size_x'], m['size_y']
        self.fw_ids = set(m['fw_ids'])
        self.age, self.hits, self.missed = 1, 1, 0


class Stitcher:
    def __init__(self, gate_m=1.0, merge_m=0.8, merge_dv_mps=1.0, coast_frames=10,
                 alpha=0.6, frame_period_s=FRAME_PERIOD_S):
        self.gate_m = gate_m
        self.merge_m = merge_m
        self.merge_dv_mps = merge_dv_mps
        self.coast_frames = coast_frames
        self.alpha = alpha
        self.dt = frame_period_s
        self.reset()

    def reset(self):
        self.objects = []
        self._next_id = 1
        # Counters for the stats card and offline evaluation
        self.merged = 0          # same-frame tracks folded into another
        self.rebirths = 0        # new radar IDs matched to an existing object

    # ── step 1: same-frame merge ─────────────────────────────────────────
    def _merge(self, tracks):
        groups = []
        for t in tracks:
            for g in groups:
                if any(math.hypot(t['lateral'] - u['lateral'], t['range'] - u['range']) < self.merge_m
                       and math.hypot(t['v_lateral'] - u['v_lateral'], t['v_range'] - u['v_range'])
                       < self.merge_dv_mps for u in g):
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

    # ── steps 2-5 ────────────────────────────────────────────────────────
    def update(self, tracks):
        """tracks: dicts with lateral, range, v_lateral, v_range, id, size_x,
        size_y. Returns the stitched objects as dicts of the same shape plus
        id (stitched), fw_ids, age, coasting."""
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
            gate = self.gate_m * (1.0 + 0.25 * o.missed)
            for mi in free_meas:
                m = meas[mi]
                d = math.hypot(m['lateral'] - o.lat, m['range'] - o.rng)
                if d <= gate:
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
            o.lat += a * (m['lateral'] - o.lat)
            o.rng += a * (m['range'] - o.rng)
            o.v_lat += a * (m['v_lateral'] - o.v_lat)
            o.v_rng += a * (m['v_range'] - o.v_rng)
            o.sx, o.sy = m['size_x'], m['size_y']
            if m['fw_ids']:
                o.fw_ids = set(m['fw_ids'])
            o.age += 1
            o.hits += 1
            o.missed = 0

        matched = [self.objects[oi] for oi, _ in pairs]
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
            # A leftover return inside the gate of an object that already
            # matched this frame, moving with it, is a second return off the
            # same target: absorb it instead of starting a new object.
            if any(math.hypot(m['lateral'] - o.lat, m['range'] - o.rng) <= self.gate_m
                   and math.hypot(m['v_lateral'] - o.v_lat, m['v_range'] - o.v_rng) < self.merge_dv_mps
                   for o in matched):
                self.merged += 1
                continue
            self.objects.append(_Obj(self._next_id, meas[mi]))
            self._next_id += 1

        return [{
            'lateral': o.lat, 'range': o.rng, 'v_lateral': o.v_lat, 'v_range': o.v_rng,
            'id': o.sid, 'fw_ids': sorted(o.fw_ids, key=str), 'size_x': o.sx, 'size_y': o.sy,
            'age': o.age, 'coasting': o.missed > 0,
        } for o in self.objects]
