# -*- coding: utf-8 -*-
"""
Tests for static / moving classification, the coverage map, CCVS ego speed
reaching the frame, and the controlled range-check comparison.
"""

import csv
import math

import pytest

from can_frame_processor import CANFrameProcessor, decode_ccvs
from can_source import CsvReplayBus
from inject_vehicle_data import decode_ccvs as injector_decode_ccvs
from inject_vehicle_data import encode_ccvs
from range_check import compare
from scene_model import (CoverageMap, SceneModel, classify_point,
                         classify_track)


# ------------------------------------------------------------ classification

def test_stationary_object_seen_from_a_moving_vehicle_is_static():
    # Dead ahead at 10 m/s: a static object closes at exactly ego speed
    assert classify_point(0.0, 20.0, -10.0, 10.0) == (pytest.approx(0.0), False)
    # 60 degrees off boresight it only closes at ego * cos(60)
    lateral, range_m = 20.0 * math.sin(math.radians(60)), 20.0 * math.cos(math.radians(60))
    residual, moving = classify_point(lateral, range_m, -5.0, 10.0)
    assert residual == pytest.approx(0.0, abs=1e-9) and not moving


def test_object_closing_on_a_stationary_radar_is_moving_and_closing():
    residual, moving = classify_point(0.0, 15.0, -2.0, 0.0)
    assert moving and residual < 0


def test_track_velocity_is_judged_over_the_ground():
    # A parked car ahead closes at ego speed: static over the ground
    assert classify_track(0.0, -12.0, 12.0)[1] is False
    # A car pulling away at the same relative rate while we are parked moves
    assert classify_track(0.0, 3.0, 0.0)[1] is True


def test_scene_reads_ego_speed_and_its_source():
    scene = SceneModel()
    scene.update({
        "ego_speed": {"ego_speed": "10.00", "source": "CCVS"},
        "Point_cloud": {"Detect_Points": [{"D_X": 0.0, "D_Y": 20.0, "Doppler": -10.0}]},
        "Tracked_obj": {"Track_Objects": [{"T_X": 1.0, "T_Y": 30.0,
                                           "T_Vx": 0.0, "T_Vy": -2.0}]},
    })
    assert scene.ego_known and scene.ego_source == "CCVS"
    counts = scene.counts()
    assert (counts["moving_points"], counts["static_points"],
            counts["moving_tracks"], counts["static_tracks"]) == (0, 1, 1, 0)


def test_scene_without_ego_speed_assumes_a_stationary_radar_and_says_so():
    scene = SceneModel()
    scene.update({"Point_cloud": {"Detect_Points": [
        {"D_X": 0.0, "D_Y": 20.0, "Doppler": -10.0}]}})
    assert not scene.ego_known
    assert scene.counts()["moving_points"] == 1


# ------------------------------------------------------------------ coverage

def test_coverage_extent_ignores_a_lone_outlier():
    coverage = CoverageMap()
    for i in range(1000):
        coverage.add(5.0 + (i % 45), -10.0 + (i % 50))   # -10..+39 deg, 5..49 m
    coverage.add(80.0, 85.0)                               # one ghost
    az_lo, az_hi, r_max = coverage.observed_extent()
    assert -12.0 <= az_lo <= -9.0
    assert 39.0 <= az_hi <= 42.0
    assert r_max <= 50.0


def test_coverage_reset_forgets_everything():
    coverage = CoverageMap()
    coverage.add(10.0, 0.0)
    coverage.reset()
    assert coverage.observed_extent() is None and list(coverage.cells()) == []


# ------------------------------------------------------------ CCVS ego speed

def test_processor_decodes_ccvs_exactly_as_the_injector_encodes_it():
    frame = encode_ccvs(13.9)
    assert decode_ccvs(frame) == injector_decode_ccvs(frame)
    assert decode_ccvs(frame) == pytest.approx(13.9, abs=0.01)


def test_ccvs_becomes_the_frame_ego_speed(tmp_path, monkeypatch):
    """Regression: CCVS reached the radar but the visualizer showed no ego
    speed, because only 0x3F5 - which the radar never sends - was decoded."""
    source = tmp_path / "source.csv"
    ccvs = " ".join("%02X" % b for b in encode_ccvs(11.1))
    with open(source, "w", newline="") as handle:
        csv.writer(handle).writerows([
            [1000.00, "18FEF111", 8, ccvs],
            [1000.01, "C1", 8, "02 01 04 03 06 05 08 07"],
            [1000.02, "501", 8, "00 00 00 00 00 00 00 00"],
        ])
    monkeypatch.chdir(tmp_path)
    processor = CANFrameProcessor(csv_filename="raw.csv",
                                  source="replay:%s" % source, replay_speed=0)
    assert processor.setup_can_bus()
    processor.collect_can_messages()
    processor._raw_csv_handle.close()

    result = processor.process_complete_frame(processor.frame_queue.get_nowait())
    assert result["ego_speed"]["source"] == "CCVS"
    assert float(result["ego_speed"]["ego_speed"]) == pytest.approx(11.1, abs=0.01)


# --------------------------------------------------------------- range check

def write_objects(path, frames):
    with open(path, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["frame_num", "timestamp", "source", "obj_index",
                         "assoc_id", "distX", "distY"])
        for frame, rows in enumerate(frames):
            for source, long_m, lat_m in rows:
                writer.writerow([frame, frame * 0.08, source, 1, "", long_m, lat_m])


def test_range_check_separates_the_object_from_the_bench(tmp_path):
    wall = ("point", 10.2, 0.3)
    empty, placed = tmp_path / "empty.csv", tmp_path / "placed.csv"
    write_objects(empty, [[wall]] * 50)
    # The object shows up 9 m too far, and never where it really is
    write_objects(placed, [[wall, ("point", 9.1, 0.1)]] * 50)

    report, _, _ = compare(str(empty), str(placed), truth_m=1.0)
    points = report["point"]
    assert points["found_at_truth_rate"] == 0.0
    assert len(points["new_cells"]) == 1               # the wall cancels out
    assert points["new_cells"][0]["range_m"] == pytest.approx(9.25)


# ------------------------------------------------- ghosts, filters, objects

from scene_model import MAX_TRACKED_OBJ, SceneConfig, time_to_collision
from session_recorder import SessionRecorder, read_session


def frame(points=(), tracks=()):
    return {"Point_cloud": {"Detect_Points": [
                {"D_X": lat, "D_Y": rng, "Doppler": 0.0} for lat, rng in points]},
            "Tracked_obj": {"Track_Objects": [
                {"T_X": lat, "T_Y": rng, "T_Vx": 0.0, "T_Vy": vy, "T_ID": tid}
                for tid, lat, rng, vy in tracks]}}


def test_untracked_point_is_a_ghost_and_tracked_one_is_not():
    config = SceneConfig(ghost_short_lived=False)
    scene = SceneModel(config=config)
    scene.update(frame(points=[(0.0, 10.0), (5.0, 30.0)], tracks=[(1, 0.2, 10.3, 0.0)]))
    near_track, alone = scene.points
    assert not near_track["ghost"]
    assert alone["ghost"] and alone["ghost_reasons"] == ["untracked"]


def test_short_lived_rule_needs_the_point_in_enough_recent_frames():
    config = SceneConfig(ghost_untracked=False, ghost_min_frames=3, ghost_window=5)
    scene = SceneModel(config=config)
    for _ in range(3):
        scene.update(frame(points=[(0.0, 20.0)]))
    scene.update(frame(points=[(0.0, 20.0), (8.0, 40.0)]))   # 40 m one is new
    steady, flicker = scene.points
    assert not steady["ghost"]
    assert flicker["ghost"] and flicker["ghost_reasons"] == ["short-lived"]


def test_hiding_ghosts_hides_them_and_both_rules_can_be_switched_off():
    config = SceneConfig(show_ghosts=False, ghost_short_lived=False)
    scene = SceneModel(config=config)
    scene.update(frame(points=[(5.0, 30.0)]))
    assert scene.points[0]["ghost"] and not scene.points[0]["visible"]

    config.ghost_untracked = False
    scene.set_config(config)
    assert not scene.points[0]["ghost"] and scene.points[0]["visible"]


def test_objects_are_closest_first_limited_and_filtered():
    tracks = [(i, 0.0, 5.0 + 3 * i, -1.0 if i % 2 else 0.0) for i in range(8)]
    config = SceneConfig(max_objects=3, ghost_short_lived=False)
    scene = SceneModel(config=config)
    scene.update(frame(tracks=tracks))
    assert [o["range"] for o in scene.objects] == [5.0, 8.0, 11.0]

    config.closest_only = True
    scene.set_config(config)
    assert [o["range"] for o in scene.objects] == [5.0]

    config.closest_only, config.show_static = False, False   # odd IDs move
    scene.set_config(config)
    assert all(o["moving"] for o in scene.objects)


def test_object_limit_cannot_exceed_what_the_radar_tracks():
    assert SceneConfig(max_objects=500).clamp().max_objects == MAX_TRACKED_OBJ
    assert SceneConfig(max_objects=0).clamp().max_objects == 1


def test_stats_cover_only_the_objects_shown():
    config = SceneConfig(max_objects=2, ghost_short_lived=False)
    scene = SceneModel(config=config)
    scene.update(frame(tracks=[(1, -2.0, 10.0, 0.0), (2, 3.0, 20.0, 0.0),
                               (3, 9.0, 50.0, 0.0)]))
    assert scene.object_stats() == {"count": 2, "lat_min": -2.0, "lat_max": 3.0,
                                    "long_min": 10.0, "long_max": 20.0}


def test_ttc_only_for_closing_objects():
    assert time_to_collision(20.0, -5.0) == pytest.approx(4.0)
    assert time_to_collision(20.0, 2.0) is None
    assert time_to_collision(20.0, -0.05) is None     # noise, not closing


def test_zones_follow_the_configured_geometry():
    config = SceneConfig(mois_length_m=3.0, mois_half_width_m=1.0, ghost_short_lived=False)
    scene = SceneModel(config=config)
    scene.update(frame(tracks=[(1, 0.5, 2.0, 0.0), (2, 0.5, 4.0, 0.0), (3, 3.0, 10.0, 0.0)]))
    by_id = {t["id"]: t for t in scene.tracks}
    assert by_id[1]["in_mois"] and not by_id[2]["in_mois"]
    assert by_id[2]["in_fcws"] and not by_id[3]["in_fcws"]


def test_settings_survive_a_round_trip_and_ignore_junk():
    config = SceneConfig(max_objects=7, mois_enabled=True, ghost_track_radius_m=2.5)
    restored = SceneConfig.from_dict(config.as_dict())
    assert restored == config
    assert SceneConfig.from_dict({"max_objects": "x", "unknown": 1}) == SceneConfig()


def test_recording_replays_the_frames_it_stored(tmp_path):
    recorder = SessionRecorder(str(tmp_path))
    path = recorder.start(settings={"max_objects": 3})
    for n in range(5):
        recorder.add({"n": n})
    recorder.stop()
    header, frames = read_session(path)
    assert header["settings"] == {"max_objects": 3}
    assert [f["n"] for _, f in frames] == list(range(5))
    assert all(b >= a for (a, _), (b, _) in zip(frames, frames[1:]))


# ------------------------------------------------- area covered: trim, furthest

def test_zero_trim_lets_the_outline_reach_every_detection():
    scene = SceneModel(config=SceneConfig(coverage_trim_pct=0.0, ghost_short_lived=False))
    for _ in range(200):
        scene.update(frame(points=[(0.0, 10.0)], tracks=[(1, 0.0, 10.0, 0.0)]))
    scene.update(frame(points=[(0.0, 25.0)], tracks=[(1, 0.0, 10.0, 0.0)]))
    assert scene.coverage_extent()[2] >= 25.0

    scene.set_config(SceneConfig(coverage_trim_pct=1.0, ghost_short_lived=False))
    assert scene.coverage_extent()[2] <= 11.0        # one stray in 201 trimmed


def test_furthest_real_skips_ghosts_and_the_last_range_bin():
    config = SceneConfig(ghost_short_lived=False)     # ghost = no track nearby
    scene = SceneModel(config=config)
    scene.update(frame(points=[(0.0, 26.0), (0.0, 40.0), (0.0, 155.7)],
                       tracks=[(1, 0.0, 26.0, 0.0), (2, 0.0, 155.7, 0.0)]))
    # 40 m is untracked (ghost); 155.7 m is beyond the coverage map
    assert scene.furthest_real[0] == pytest.approx(26.0)

    scene.reset_coverage()
    assert scene.furthest_real is None


def test_changing_ghost_rules_restarts_the_furthest_record():
    scene = SceneModel(config=SceneConfig(ghost_untracked=False, ghost_short_lived=False))
    scene.update(frame(points=[(0.0, 40.0)]))
    assert scene.furthest_real[0] == pytest.approx(40.0)
    scene.set_config(SceneConfig(ghost_untracked=True, ghost_short_lived=False))
    assert scene.furthest_real is None                 # 40 m is now a ghost


def test_reset_map_forgets_coverage_furthest_and_point_history():
    """Regression: RESET MAP left the 30-frame point history behind, so the
    range-Doppler / range-azimuth panels kept old points and regrew their axes."""
    scene = SceneModel(config=SceneConfig(ghost_untracked=False, ghost_short_lived=False))
    for _ in range(10):
        scene.update(frame(points=[(0.0, 40.0)]))
    scene.reset_coverage()
    assert len(scene.history) == 0
    assert scene.coverage.total == 0 and scene.furthest_real is None


# ── Modes, detection limit and reset ───────────────────────────────────────

def test_modes_are_mutually_exclusive_and_default_to_normal():
    from scene_model import active_mode
    assert active_mode(SceneConfig()) == 'normal'
    both = SceneConfig(fcws_enabled=True, mois_enabled=True).clamp()
    assert active_mode(both) == 'fcws' and not both.mois_enabled


def test_only_objects_inside_the_active_limit_are_objects():
    tracks = [(1, 0.0, 10.0, 0.0), (2, 5.0, 10.0, 0.0), (3, 0.0, 60.0, 0.0)]
    # NORMAL with a 30 m / +-4 m limit: track 1 inside, 2 too wide, 3 too far
    config = SceneConfig(ghost_short_lived=False, max_objects=10,
                         normal_max_range_m=30.0, normal_half_width_m=4.0)
    scene = SceneModel(config=config)
    scene.update(frame(points=[(0.0, 10.0), (0.0, 60.0)], tracks=tracks))
    assert [t["id"] for t in scene.objects] == [1]
    assert sorted(t["id"] for t in scene.outside) == [2, 3]
    assert [p["in_limit"] for p in scene.points] == [True, False]
    assert scene.counts()["static_tracks"] == 1 and scene.counts()["static_points"] == 1
    # FCWS: the corridor is the limit (+-1.75 m, 0.5-80 m)
    config.fcws_enabled = True
    scene.set_config(config)
    assert sorted(t["id"] for t in scene.objects) == [1, 3]
    # MOIS: only the near zone (3.7 m) - nothing here
    config.fcws_enabled, config.mois_enabled = False, True
    scene.set_config(config)
    assert scene.objects == [] and len(scene.outside) == 3


def test_reset_cleans_the_entire_map():
    scene = SceneModel(config=SceneConfig(ghost_short_lived=False))
    scene.update(frame(points=[(0.0, 10.0)], tracks=[(1, 0.0, 10.0, 0.0)]))
    assert scene.points and scene.objects and scene.history
    scene.reset()
    assert (scene.points, scene.tracks, scene.objects, scene.outside) == ([], [], [], [])
    assert not scene.history and scene.furthest_real is None
    assert scene.coverage.cells() == [] or not any(scene.coverage.cells())
