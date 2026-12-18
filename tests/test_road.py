"""Road scene, simulated: the three problems seen on the first drive.

Ego at 60 km/h, above the Orion v0.5 Doppler limit (15.17 m/s); radar turned
10.5 deg so targets show left of where they are; no CAN ego speed.
  - parked cars at the kerb must come out static, not moving;
  - the car ahead in our lane, at our speed, must be detected and listed
    before roadside objects that are closer;
  - a fast oncoming car reported as three churning radar tracks with wrapped
    velocities must stay one object.
"""
import math

from ego_estimator import EgoEstimator, ORION_VMAX_MPS, wrap
from scene_model import SceneConfig, SceneModel, rotate

DT = 0.08
EGO = 60 / 3.6                       # 16.67 m/s
MOUNT_ERROR_DEG = -10.5              # radar reports targets 10.5 deg to the left


def reported(lat, rng):
    return rotate(lat, rng, MOUNT_ERROR_DEG)


def doppler(lat, rng, v_lat, v_rng):
    r = math.hypot(lat, rng)
    return wrap((lat * v_lat + rng * v_rng) / r, ORION_VMAX_MPS)


def road_frames(n=150):
    parked = [(3.6, 15.0 + 13.0 * k) for k in range(8)]          # kerb, right
    poles = [(-5.5, 8.0 + 9.0 * k) for k in range(12)]           # road edge, left
    oncoming_rng0 = 90.0
    frames = []
    for f in range(n):
        t = f * DT
        points, tracks = [], []
        for lat, r0 in parked + poles:
            rng = r0 - EGO * t
            while rng < 3.0:
                rng += 110.0                                     # next one comes into view
            lx, ly = reported(lat, rng)
            points.append({'D_X': lx, 'D_Y': ly, 'Doppler': doppler(lat, rng, 0.0, -EGO)})
        for k, (lat, r0) in enumerate(parked):
            rng = r0 - EGO * t
            wraps = 0
            while rng < 3.0:
                rng += 110.0
                wraps += 1
            lx, ly = reported(lat, rng)
            # Firmware track velocity: radial Doppler, wrapped (+13.7 m/s, "receding")
            tracks.append({'T_ID': 10 + k + 8 * wraps, 'T_X': lx, 'T_Y': ly, 'T_Vx': 0.0,
                           'T_Vy': doppler(lat, rng, 0.0, -EGO)})
        # Lead car in our lane at our speed: relative velocity zero
        lx, ly = reported(0.0, 30.0)
        tracks.append({'T_ID': 1, 'T_X': lx, 'T_Y': ly, 'T_Vx': 0.0, 'T_Vy': 0.0})
        points.append({'D_X': lx, 'D_Y': ly, 'Doppler': 0.0})
        # Oncoming car, left lane, 60 km/h: closing at 33.3 m/s
        rng = oncoming_rng0 - 2 * EGO * t
        if 5.0 < rng:
            for part, off in enumerate((0.0, 2.0, 4.0)):         # three reflections
                if (f + part) % 5 == 0:
                    continue                                     # each drops out now and then
                lx, ly = reported(-3.5, rng + off)
                tracks.append({'T_ID': 40 + part + 3 * (f // 4),  # IDs churn every 4 frames
                               'T_X': lx, 'T_Y': ly, 'T_Vx': 0.0,
                               'T_Vy': doppler(-3.5, rng + off, 0.0, -2 * EGO)})
        frames.append({'Point_cloud': {'Detect_Points': points},
                       'Tracked_obj': {'Track_Objects': tracks}, '_oncoming': rng})
    return frames


def test_ego_estimate_above_the_doppler_limit():
    est = EgoEstimator()
    v = None
    for frame in road_frames(40):
        pts = [(p['D_X'], p['D_Y'], p['Doppler']) for p in frame['Point_cloud']['Detect_Points']]
        v = est.update(pts)
    assert v is not None and abs(v - EGO) < 0.5


def test_ego_estimate_follows_from_rest():
    est = EgoEstimator()
    v_true = 0.0
    for f in range(400):                     # 0 -> 90 km/h at 0.8 m/s^2
        v_true = min(25.0, f * DT * 0.8)
        pts = [(lat, r, wrap(-v_true * r / math.hypot(lat, r), ORION_VMAX_MPS))
               for lat, r in [(3.5, 12), (3.5, 25), (-5, 9), (-5, 30), (4, 50), (-4, 70), (6, 20)]]
        v = est.update(pts)
    assert abs(v - 25.0) < 0.6


def scene_run(config):
    scene = SceneModel(config=config)
    ids_oncoming, lead_first, parked_static, parked_total = set(), 0, 0, 0
    frames = road_frames()
    for f, frame in enumerate(frames):
        scene.update(frame)
        if f < 30:
            continue
        for t in scene.tracks:
            if t['lateral'] < -2.0 and abs(t['lateral'] + 3.5) < 1.5 and t['range'] > 5:
                ids_oncoming.add(t['id'])
            if t['lateral'] > 2.5 and t['range'] > 5 and t['age'] > 5:
                parked_total += 1
                parked_static += not t['moving']
        if scene.objects and abs(scene.objects[0]['range'] - 30.0) < 1.0:
            lead_first += 1
    return scene, ids_oncoming, lead_first, parked_static, parked_total, len(frames) - 30


def test_road_scene_with_fixes():
    config = SceneConfig(azimuth_offset_deg=10.5, max_objects=5, ghost_short_lived=False)
    scene, oncoming, lead_first, static, total, n = scene_run(config)
    assert scene.ego_source == 'radar estimate' and abs(scene.ego_mps - EGO) < 0.5
    assert len(oncoming) <= 2, oncoming
    assert lead_first == n                      # car ahead listed first every frame
    lead = [t for t in scene.objects if abs(t['range'] - 30) < 1][0]
    assert lead['moving'] and abs(lead['lateral']) < 0.3
    assert static >= 0.9 * total, (static, total)


def test_road_scene_before_the_fixes_shows_the_reported_problems():
    """Same drive with the old behaviour: no correction, no ego, no wrap."""
    config = SceneConfig(max_objects=5, ghost_short_lived=False, vmax_mps=0.0, ego_mode=2,
                         stitch_vehicle_length_m=0.0, stitch_vehicle_width_m=0.0,
                         in_path_half_width_m=0.0)
    scene, oncoming, lead_first, static, total, n = scene_run(config)
    assert not scene.ego_known
    assert static < 0.1 * total                 # parked cars "moving"
    assert lead_first < n // 2                  # car ahead not first
