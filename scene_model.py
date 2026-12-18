# -*- coding: utf-8 -*-
"""
Scene model behind the visualizer: static / moving classification and the
area the radar has actually covered.

Kept free of Qt so the logic can be tested without a display.

Coordinates follow the processor's frame JSON: D_X / T_X are lateral (m,
positive to the right), D_Y / T_Y are range along boresight (m). Point Doppler
is radial velocity relative to the radar, negative when closing. Track
velocity (T_Vx lateral, T_Vy range) is relative to the radar as well.

Static vs moving needs ego speed. A stationary object seen from a vehicle
moving forward at v closes at v * cos(azimuth), so its Doppler is
-v * cos(azimuth); what is left after removing that is the object's own
motion. With no ego speed the radar is assumed stationary - right on a bench,
wrong in a vehicle - and the model says so via ego_known.
"""

import math
from collections import deque
from dataclasses import dataclass, fields

from ego_estimator import EgoEstimator, ORION_VMAX_MPS, wrap
from stitcher import Stitcher

# Residual speed above which a detection counts as moving. One Doppler bin on
# the bench unit is about 0.13 m/s, so this sits well clear of quantisation.
MOVING_THRESHOLD_MPS = 0.6

# Frames of point history kept for the range-Doppler / range-azimuth panels.
# The radar sends ~4 points a frame, too sparse to read one frame at a time.
HISTORY_FRAMES = 30

# The firmware's own limit on tracked objects (wnc_header.h MAX_TRACKED_OBJ).
# The object limit can never be set above it.
MAX_TRACKED_OBJ = 24

# Relative closing speed below which TTC is not reported: dividing by a speed
# that is really noise gives a meaningless, huge time.
MIN_CLOSING_MPS = 0.1


@dataclass
class SceneConfig:
    """Everything an operator can change about what counts and what shows."""

    # Ghosts: a point is a ghost if ANY enabled rule says so
    ghost_untracked: bool = True       # no track within ghost_track_radius_m
    ghost_track_radius_m: float = 1.5
    ghost_short_lived: bool = True     # seen in < ghost_min_frames of the last ghost_window
    ghost_min_frames: int = 3
    ghost_window: int = 10
    show_ghosts: bool = True

    # Which objects (tracks) are shown and counted
    show_static: bool = True
    show_moving: bool = True
    closest_only: bool = False
    max_objects: int = 5               # 1 .. MAX_TRACKED_OBJ, in-path first, then closest
    # Objects within this distance of the radar's centre line are "in path"
    # and listed before anything at the roadside, however close that is.
    in_path_half_width_m: float = 1.75

    # Radar mounting and Doppler
    # Added to every reported azimuth (deg, + = turn targets to the right).
    # Use it when a target straight ahead shows off-centre.
    azimuth_offset_deg: float = 0.0
    # Unambiguous relative speed of the radar's chirp (m/s); Doppler beyond it
    # wraps. 15.17 for Orion v0.5. 0 = treat Doppler as never wrapping.
    vmax_mps: float = ORION_VMAX_MPS
    # Ego speed: 0 = CAN (CCVS) when the frame has it, else estimated from
    # the radar's stationary returns; 1 = always the radar estimate;
    # 2 = CAN only.
    ego_mode: int = 0

    # Visualizer modes and their zones. Defaults for FCWS follow the v2
    # firmware corridor (+-1.75 m, 0.5-80 m). The MOIS zone is a placeholder:
    # set it to the vehicle's MOIS specification.
    fcws_enabled: bool = False         # default mode is NORMAL
    fcws_half_width_m: float = 1.75
    fcws_min_range_m: float = 0.5
    fcws_max_range_m: float = 80.0
    mois_enabled: bool = False
    mois_half_width_m: float = 1.75
    mois_length_m: float = 3.7
    # NORMAL mode (neither FCWS nor MOIS): the area objects are detected in.
    # Modes are mutually exclusive; whichever is active sets the limit, and
    # anything outside it is drawn grey and not counted as an object.
    normal_max_range_m: float = 150.0
    normal_half_width_m: float = 50.0

    # Area covered: share of detections ignored at each edge of the outline,
    # so a few stray returns cannot stretch it. 0 = every detection counts.
    coverage_trim_pct: float = 1.0

    # Frame stitching (stitcher.py): one object per real target across frames.
    # Same-frame tracks closer than stitch_merge_m that move alike become one;
    # a target the radar loses and re-reports under a new ID within
    # stitch_gate_m keeps its object; unmatched objects coast up to
    # stitch_coast_frames frames before they are dropped.
    stitch_enabled: bool = True
    stitch_gate_m: float = 1.0
    stitch_merge_m: float = 0.8
    stitch_coast_frames: int = 10
    # A vehicle reflects from several places along its length; tracks whose
    # centres sit within this box of each other, moving alike, are one object.
    stitch_vehicle_length_m: float = 4.5
    stitch_vehicle_width_m: float = 1.5

    def clamp(self):
        # NORMAL, FCWS and MOIS are mutually exclusive (old settings may have both)
        if self.fcws_enabled and self.mois_enabled:
            self.mois_enabled = False
        self.coverage_trim_pct = max(0.0, min(float(self.coverage_trim_pct), 10.0))
        self.max_objects = max(1, min(int(self.max_objects), MAX_TRACKED_OBJ))
        self.ghost_window = max(1, int(self.ghost_window))
        self.ghost_min_frames = max(1, min(int(self.ghost_min_frames), self.ghost_window))
        self.stitch_gate_m = max(0.1, min(float(self.stitch_gate_m), 5.0))
        self.stitch_merge_m = max(0.0, min(float(self.stitch_merge_m), 3.0))
        self.stitch_coast_frames = max(0, min(int(self.stitch_coast_frames), 50))
        self.stitch_vehicle_length_m = max(0.0, min(float(self.stitch_vehicle_length_m), 10.0))
        self.stitch_vehicle_width_m = max(0.0, min(float(self.stitch_vehicle_width_m), 3.0))
        self.in_path_half_width_m = max(0.0, min(float(self.in_path_half_width_m), 10.0))
        self.azimuth_offset_deg = max(-30.0, min(float(self.azimuth_offset_deg), 30.0))
        self.vmax_mps = max(0.0, min(float(self.vmax_mps), 100.0))
        self.ego_mode = int(self.ego_mode) if int(self.ego_mode) in (0, 1, 2) else 0
        return self

    def as_dict(self):
        return {f.name: getattr(self, f.name) for f in fields(self)}

    @classmethod
    def from_dict(cls, values):
        """Build from stored settings, ignoring unknown keys and bad values."""
        config = cls()
        for f in fields(cls):
            if f.name not in (values or {}):
                continue
            raw = values[f.name]
            try:
                if f.type in (bool, 'bool'):
                    value = raw if isinstance(raw, bool) else str(raw).lower() in ('1', 'true', 'yes')
                elif f.type in (int, 'int'):
                    value = int(float(raw))
                else:
                    value = float(raw)
            except (TypeError, ValueError):
                continue
            setattr(config, f.name, value)
        return config.clamp()


def time_to_collision(range_m, v_range):
    """Seconds until contact at the current relative closing speed, or None
    when the object is not closing."""
    if v_range >= -MIN_CLOSING_MPS or range_m <= 0:
        return None
    return range_m / -v_range


def in_fcws_zone(lateral, range_m, config):
    return (abs(lateral) <= config.fcws_half_width_m
            and config.fcws_min_range_m <= range_m <= config.fcws_max_range_m)


def in_mois_zone(lateral, range_m, config):
    return abs(lateral) <= config.mois_half_width_m and 0.0 <= range_m <= config.mois_length_m


def active_mode(config):
    """'fcws', 'mois' or 'normal' - exactly one is active."""
    if config.fcws_enabled:
        return 'fcws'
    if config.mois_enabled:
        return 'mois'
    return 'normal'


def in_limit(lateral, range_m, config):
    """Inside the active mode's detection area."""
    mode = active_mode(config)
    if mode == 'fcws':
        return in_fcws_zone(lateral, range_m, config)
    if mode == 'mois':
        return in_mois_zone(lateral, range_m, config)
    return abs(lateral) <= config.normal_half_width_m and 0.0 <= range_m <= config.normal_max_range_m


def azimuth_deg(lateral, range_m):
    """Azimuth from boresight, positive to the right."""
    return math.degrees(math.atan2(lateral, range_m))


def classify_point(lateral, range_m, doppler, ego_mps, vmax_mps=0.0):
    """(residual_mps, moving) for one detection.

    residual is the Doppler left after removing what a stationary object
    would show; its sign keeps the closing (<0) / opening (>0) sense. With
    vmax_mps set, the comparison is made modulo the radar's Doppler wrap, so
    a parked car passed above the radar's speed limit still counts as static.
    """
    expected = -ego_mps * math.cos(math.atan2(lateral, range_m))
    residual = wrap(doppler - expected, vmax_mps)
    return residual, abs(residual) > MOVING_THRESHOLD_MPS


def rotate(lateral, range_m, offset_deg):
    """Turn a position (or velocity) by offset_deg, + to the right."""
    if not offset_deg:
        return lateral, range_m
    o = math.radians(offset_deg)
    c, s = math.cos(o), math.sin(o)
    return lateral * c + range_m * s, -lateral * s + range_m * c


def classify_track(v_lateral, v_range, ego_mps):
    """(ground_speed_mps, moving) for one track, from its relative velocity."""
    ground = math.hypot(v_lateral, v_range + ego_mps)
    return ground, ground > MOVING_THRESHOLD_MPS


class CoverageMap:
    """Polar occupancy grid: how often each range/azimuth cell had a detection.

    Built up over time, it shows the area the radar really sees on this
    mounting, as opposed to its datasheet field of view.
    """

    def __init__(self, max_range=120.0, range_step=1.0,
                 az_limit=90.0, az_step=3.0):
        self.max_range = max_range
        self.range_step = range_step
        self.az_limit = az_limit
        self.az_step = az_step
        self.n_range = int(math.ceil(max_range / range_step))
        self.n_az = int(round(2 * az_limit / az_step))
        self.reset()

    def reset(self):
        self.counts = [[0] * self.n_az for _ in range(self.n_range)]
        self.total = 0
        self.peak = 0

    def add(self, range_m, az_deg):
        if not (0.0 <= range_m < self.max_range and -self.az_limit <= az_deg < self.az_limit):
            return
        ri = int(range_m / self.range_step)
        ai = int((az_deg + self.az_limit) / self.az_step)
        self.counts[ri][ai] += 1
        self.total += 1
        self.peak = max(self.peak, self.counts[ri][ai])

    def cells(self):
        """Yield (range_lo, range_hi, az_lo, az_hi, count) for occupied cells."""
        for ri, row in enumerate(self.counts):
            for ai, count in enumerate(row):
                if count:
                    yield (ri * self.range_step, (ri + 1) * self.range_step,
                           ai * self.az_step - self.az_limit,
                           (ai + 1) * self.az_step - self.az_limit, count)

    def observed_extent(self, trim=0.01):
        """(az_min, az_max, range_max) covering all but `trim` of detections
        at each edge, or None before anything has been seen. Trimming keeps a
        single multipath ghost from defining the field of view."""
        if not self.total:
            return None
        az_marginal = [sum(row[ai] for row in self.counts) for ai in range(self.n_az)]
        range_marginal = [sum(row) for row in self.counts]
        cut = self.total * trim

        def first_over(marginal):
            running = 0
            for index, count in enumerate(marginal):
                running += count
                if running > cut:
                    return index
            return len(marginal) - 1

        az_lo = first_over(az_marginal)
        az_hi = len(az_marginal) - 1 - first_over(az_marginal[::-1])
        r_hi = len(range_marginal) - 1 - first_over(range_marginal[::-1])
        return (az_lo * self.az_step - self.az_limit,
                (az_hi + 1) * self.az_step - self.az_limit,
                (r_hi + 1) * self.range_step)


class SceneModel:
    """Classified view of the latest frame, plus history and coverage."""

    # A point within this distance of one in an earlier frame counts as the
    # same detection seen again, for the short-lived ghost rule.
    PERSISTENCE_RADIUS_M = 1.0

    def __init__(self, history_frames=HISTORY_FRAMES, coverage=None, config=None):
        self.coverage = coverage or CoverageMap()
        self.config = (config or SceneConfig()).clamp()
        self.history = deque(maxlen=history_frames)
        self.points = []
        self.tracks = []
        self.objects = []       # the tracks shown: filtered, closest first, limited
        self.outside = []       # tracks that pass the filters but lie outside the limit
        self.ego_mps = 0.0
        self.ego_known = False
        self.ego_source = None
        self.ego_can = None          # last CAN (CCVS) speed, m/s
        self.ego_estimate = None     # last radar estimate, m/s
        self.ego_estimator = EgoEstimator(vmax_mps=self.config.vmax_mps)
        self._track_age = {}
        self.raw_tracks = []    # the radar's own tracks, before stitching
        self.stitcher = self._make_stitcher()
        # Furthest detection that is not a ghost, since the last reset:
        # (radial m, azimuth deg, lateral, range) or None
        self.furthest_real = None

    STITCH_FIELDS = ('stitch_enabled', 'stitch_gate_m', 'stitch_merge_m', 'stitch_coast_frames',
                     'stitch_vehicle_length_m', 'stitch_vehicle_width_m', 'vmax_mps')

    def _make_stitcher(self):
        c = self.config
        return Stitcher(gate_m=c.stitch_gate_m, merge_m=c.stitch_merge_m,
                        coast_frames=c.stitch_coast_frames,
                        vehicle_length_m=c.stitch_vehicle_length_m,
                        vehicle_width_m=c.stitch_vehicle_width_m,
                        vmax_mps=c.vmax_mps)

    GHOST_FIELDS = ('ghost_untracked', 'ghost_track_radius_m', 'ghost_short_lived',
                    'ghost_min_frames', 'ghost_window')

    def set_config(self, config):
        old = self.config.as_dict()
        self.config = config.clamp()
        # New ghost rules redefine "real": restart the furthest-detection record
        if any(old[name] != getattr(self.config, name) for name in self.GHOST_FIELDS):
            self.furthest_real = None
        if any(old[name] != getattr(self.config, name) for name in self.STITCH_FIELDS):
            self.stitcher = self._make_stitcher()
        if old['vmax_mps'] != self.config.vmax_mps:
            self.ego_estimator = EgoEstimator(vmax_mps=self.config.vmax_mps)
        self._classify()

    def coverage_extent(self):
        """Area-covered outline with the configured trim."""
        return self.coverage.observed_extent(trim=self.config.coverage_trim_pct / 100.0)

    def reset_coverage(self):
        """Forget everything accumulated: coverage, the furthest detection and
        the point history behind the range-Doppler / range-azimuth panels."""
        self.coverage.reset()
        self.furthest_real = None
        self.history.clear()

    def reset(self):
        """Clean the entire map: accumulated state and the current frame."""
        self.reset_coverage()
        self.points, self.tracks, self.objects, self.outside = [], [], [], []
        self.raw_tracks = []
        self._track_age = {}
        self.stitcher.reset()
        self.ego_estimator.reset()
        self.ego_estimate = None

    def update(self, frame):
        frame = frame or {}
        config = self.config
        ego = frame.get('ego_speed') or {}
        try:
            self.ego_can = float(ego.get('ego_speed'))
            can_source = ego.get('source') or 'CAN'
        except (TypeError, ValueError):
            self.ego_can, can_source = None, None

        raw_points = ((frame.get('Point_cloud') or {}).get('Detect_Points') or [])
        raw_tracks = ((frame.get('Tracked_obj') or {}).get('Track_Objects') or [])

        parsed = []
        for point in raw_points:
            try:
                lateral = float(point.get('D_X', 0.0))
                range_m = float(point.get('D_Y', 0.0))
                doppler = float(point.get('Doppler', 0.0) or 0.0)
            except (TypeError, ValueError):
                continue
            lateral, range_m = rotate(lateral, range_m, config.azimuth_offset_deg)
            parsed.append((lateral, range_m, doppler, point.get('Peak')))

        # The estimate runs every frame so it is ready the moment CAN drops out.
        # The fit is about angles, not the offset: rotated positions are fine.
        if config.ego_mode != 2:
            self.ego_estimate = self.ego_estimator.update(
                [(lat, rng, dop) for lat, rng, dop, _ in parsed])
        if config.ego_mode != 1 and self.ego_can is not None:
            self.ego_mps, self.ego_known, self.ego_source = self.ego_can, True, can_source
        elif config.ego_mode != 2 and self.ego_estimate is not None:
            self.ego_mps, self.ego_known, self.ego_source = self.ego_estimate, True, 'radar estimate'
        else:
            self.ego_mps, self.ego_known, self.ego_source = 0.0, False, None

        self.points = []
        for lateral, range_m, doppler, peak in parsed:
            residual, moving = classify_point(lateral, range_m, doppler, self.ego_mps,
                                              config.vmax_mps)
            radial = math.hypot(lateral, range_m)
            az = azimuth_deg(lateral, range_m)
            self.points.append({
                'lateral': lateral, 'range': range_m, 'radial': radial,
                'azimuth': az, 'doppler': doppler, 'residual': residual,
                'moving': moving, 'peak': peak,
            })
            self.coverage.add(radial, az)

        measured = []
        for track in raw_tracks:
            try:
                lateral, range_m = rotate(float(track.get('T_X', 0.0)),
                                          float(track.get('T_Y', 0.0)), config.azimuth_offset_deg)
                v_lateral, v_range = rotate(float(track.get('T_Vx', 0.0) or 0.0),
                                            float(track.get('T_Vy', 0.0) or 0.0),
                                            config.azimuth_offset_deg)
                measured.append({
                    'lateral': lateral, 'range': range_m,
                    'v_lateral': v_lateral, 'v_range': v_range,
                    'id': track.get('T_ID'),
                    'size_x': float(track.get('T_SX', 0.0) or 0.0),
                    'size_y': float(track.get('T_SY', 0.0) or 0.0),
                })
            except (TypeError, ValueError):
                continue

        # Consecutive frames each radar track identity has been present
        ages = {}
        for m in measured:
            key = m['id']
            if key is not None:
                ages[key] = self._track_age.get(key, 0) + 1
                m['age'] = ages[key]
            else:
                m['age'] = 1
        self._track_age = ages
        self.raw_tracks = [self._track_dict(m) for m in measured]

        if self.config.stitch_enabled:
            self.tracks = [self._track_dict(m) for m in self.stitcher.update(measured)]
        else:
            self.tracks = self.raw_tracks

        self.history.append(self.points)
        self._classify()

    def _track_dict(self, m):
        ground, moving = classify_track(m['v_lateral'], m['v_range'], self.ego_mps)
        if moving and not m.get('v_measured') and self.config.vmax_mps > 0 and self.ego_known:
            # The radar's own track velocity comes from Doppler and wraps above
            # the Doppler limit: a parked car passed at 60 km/h shows as
            # receding at 13.7 m/s. Compare the radial part modulo the wrap.
            radial = math.hypot(m['lateral'], m['range'])
            if radial > 0.5:
                c = m['range'] / radial
                v_r = (m['lateral'] * m['v_lateral'] + m['range'] * m['v_range']) / radial
                if abs(wrap(v_r + self.ego_mps * c, self.config.vmax_mps)) <= MOVING_THRESHOLD_MPS:
                    moving = False
                    ground = abs(wrap(v_r + self.ego_mps * c, self.config.vmax_mps))
        return {
            'lateral': m['lateral'], 'range': m['range'],
            'radial': math.hypot(m['lateral'], m['range']),
            'azimuth': azimuth_deg(m['lateral'], m['range']),
            'v_lateral': m['v_lateral'], 'v_range': m['v_range'],
            'ground_speed': ground, 'moving': moving,
            'ttc': time_to_collision(m['range'], m['v_range']),
            'id': m['id'], 'size_x': m['size_x'], 'size_y': m['size_y'],
            'age': m['age'],
            'fw_ids': m.get('fw_ids', [m['id']] if m['id'] is not None else []),
            'coasting': m.get('coasting', False),
        }

    # ── Ghosts, zones and the visible selection ────────────────────────────

    def _classify(self):
        """Apply the current config: ghost flags, zones and what is shown."""
        config = self.config
        window = list(self.history)[-config.ghost_window:]

        for point in self.points:
            reasons = []
            if config.ghost_untracked and not any(
                    math.hypot(point['lateral'] - t['lateral'],
                               point['range'] - t['range']) <= config.ghost_track_radius_m
                    for t in self.tracks):
                reasons.append('untracked')
            if config.ghost_short_lived:
                seen = sum(
                    any(math.hypot(point['lateral'] - p['lateral'],
                                   point['range'] - p['range']) <= self.PERSISTENCE_RADIUS_M
                        for p in frame)
                    for frame in window)
                if seen < config.ghost_min_frames:
                    reasons.append('short-lived')
            point['ghost'] = bool(reasons)
            point['ghost_reasons'] = reasons
            point['in_fcws'] = in_fcws_zone(point['lateral'], point['range'], config)
            point['in_mois'] = in_mois_zone(point['lateral'], point['range'], config)
            point['in_limit'] = in_limit(point['lateral'], point['range'], config)
            point['visible'] = self._passes(point) and (config.show_ghosts or not point['ghost'])

            # "Real" means not a ghost and inside the coverage map: returns at
            # the radar's last range bin (~156 m on the bench unit) are an
            # artefact, and fall outside it.
            if (not point['ghost'] and point['radial'] < self.coverage.max_range
                    and (self.furthest_real is None
                         or point['radial'] > self.furthest_real[0])):
                self.furthest_real = (point['radial'], point['azimuth'],
                                      point['lateral'], point['range'])

        for track in self.tracks:
            # Tracks are confirmed by the radar's tracker, so only the
            # short-lived rule applies to them.
            track['ghost'] = (config.ghost_short_lived
                              and track['age'] < config.ghost_min_frames)
            track['in_fcws'] = in_fcws_zone(track['lateral'], track['range'], config)
            track['in_mois'] = in_mois_zone(track['lateral'], track['range'], config)
            track['in_limit'] = in_limit(track['lateral'], track['range'], config)
            track['in_path'] = abs(track['lateral']) <= config.in_path_half_width_m

        # In-path objects first, then the closest: on a road the closest
        # returns are usually parked cars and the kerb, and a plain
        # closest-first list pushed the car ahead out of the object limit.
        candidates = sorted(
            (t for t in self.tracks
             if self._passes(t) and (config.show_ghosts or not t['ghost'])),
            key=lambda t: (not t['in_path'], t['radial']))
        limit = 1 if config.closest_only else config.max_objects
        # Only objects inside the active limit are detected objects
        self.objects = [t for t in candidates if t['in_limit']][:limit]
        self.outside = [t for t in candidates if not t['in_limit']]
        shown = {id(t) for t in self.objects}
        for track in self.tracks:
            track['visible'] = id(track) in shown

    def _passes(self, item):
        return self.config.show_moving if item['moving'] else self.config.show_static

    def object_stats(self):
        """Count and extent of the objects currently shown."""
        objects = self.objects
        if not objects:
            return {'count': 0, 'lat_min': None, 'lat_max': None,
                    'long_min': None, 'long_max': None}
        lats = [t['lateral'] for t in objects]
        longs = [t['range'] for t in objects]
        return {'count': len(objects), 'lat_min': min(lats), 'lat_max': max(lats),
                'long_min': min(longs), 'long_max': max(longs)}

    def counts(self):
        points = [p for p in self.points if p.get('in_limit', True)]
        tracks = [t for t in self.tracks if t.get('in_limit', True)]
        return {
            'moving_points': sum(p['moving'] for p in points),
            'static_points': sum(not p['moving'] for p in points),
            'moving_tracks': sum(t['moving'] for t in tracks),
            'static_tracks': sum(not t['moving'] for t in tracks),
            'ghost_points': sum(p.get('ghost', False) for p in points),
        }
