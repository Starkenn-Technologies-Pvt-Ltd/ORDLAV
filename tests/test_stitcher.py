"""Frame stitching: one object per real target across radar frames."""
import random

from scene_model import SceneConfig, SceneModel
from stitcher import Stitcher


def trk(lat, rng, vl=0.0, vr=0.0, tid=None):
    return dict(lateral=lat, range=rng, v_lateral=vl, v_range=vr, id=tid, size_x=0.5, size_y=0.5)


def test_new_radar_id_near_lost_object_keeps_the_object():
    s = Stitcher()
    for _ in range(5):
        out = s.update([trk(0.2, 3.7, tid=4)])
    sid = out[0]['id']
    for _ in range(4):                       # radar loses it for 4 frames
        out = s.update([])
        assert out and out[0]['coasting']
    out = s.update([trk(0.3, 3.65, tid=9)])  # comes back under a new ID
    assert [o['id'] for o in out] == [sid]
    assert not out[0]['coasting'] and s.rebirths == 1


def test_object_dropped_after_coast_limit():
    s = Stitcher(coast_frames=3)
    s.update([trk(0, 5, tid=1)])
    for _ in range(3):
        assert s.update([])
    assert s.update([]) == []


def test_two_tracks_on_one_mover_become_one_object():
    s = Stitcher()
    out = s.update([trk(0.0, 4.0, 0, -1.0, 1), trk(0.4, 4.2, 0, -1.1, 2)])
    assert len(out) == 1 and out[0]['fw_ids'] == [1, 2] and s.merged == 1


def test_crossing_targets_with_different_speeds_stay_apart():
    s = Stitcher()
    out = s.update([trk(0.0, 4.0, 0, -1.5, 1), trk(0.5, 4.0, 0, 1.5, 2)])
    assert len(out) == 2


def test_walker_with_id_churn_and_dropouts_is_one_object():
    rnd = random.Random(1)
    s = Stitcher()
    ids, rid, rng = set(), 1, 8.0
    for k in range(150):                     # 12 s walking towards the radar at 0.5 m/s
        rng -= 0.5 * 0.08
        if k % 20 == 0:
            rid += 1                         # radar re-issues an ID every 1.6 s
        if rnd.random() < 0.2:
            frame = []                       # 20 % missed frames
        else:
            frame = [trk(rnd.gauss(0, 0.15), rng + rnd.gauss(0, 0.1), 0, -0.5, rid)]
            if rnd.random() < 0.4:           # a second return off the same person
                frame.append(trk(rnd.gauss(0.3, 0.15), rng + 0.3, 0, -0.55, rid + 100))
        for o in s.update(frame):
            ids.add(o['id'])
    assert len(ids) == 1


def test_scene_uses_stitched_objects_and_can_switch_off():
    scene = SceneModel()
    frame = lambda tid: {'Tracked_obj': {'Track_Objects': [
        {'T_ID': tid, 'T_X': 0.1, 'T_Y': 3.7, 'T_Vx': 0, 'T_Vy': 0}]}}
    scene.update(frame(4)); scene.update({}); scene.update(frame(9))
    assert len({t['id'] for t in scene.tracks}) == 1 and scene.tracks[0]['age'] == 3
    assert scene.raw_tracks[0]['id'] == 9

    config = SceneConfig(stitch_enabled=False)
    scene.set_config(config)
    scene.update(frame(9))
    assert scene.tracks[0]['id'] == 9 and scene.tracks[0]['age'] == 2


def test_reset_clears_stitched_objects():
    scene = SceneModel()
    scene.update({'Tracked_obj': {'Track_Objects': [{'T_ID': 1, 'T_X': 0, 'T_Y': 5}]}})
    scene.reset()
    assert scene.stitcher.objects == [] and scene.raw_tracks == []
    scene.update({})
    assert scene.tracks == []
