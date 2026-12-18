"""Camera mount, projection, recording layout and offline review."""
import csv
import json
import os
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

import camera_capture as cc
from session_recorder import SessionRecorder, read_session, session_camera_folder

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import session_review  # noqa: E402

W, H = 1280, 720


def test_target_straight_ahead_is_centred_and_right_is_right():
    m = cc.apply_preset(cc.CameraMount(), "above")
    u, v = cc.project(0.0, 5.0, m, W, H)
    assert abs(u - W / 2) < 1e-6 and v > H / 2          # camera above: target below centre
    assert cc.project(1.0, 5.0, m, W, H)[0] > W / 2
    assert cc.project(-1.0, 5.0, m, W, H)[0] < W / 2


def test_cabin_camera_behind_radar_sees_target_with_parallax():
    m = cc.apply_preset(cc.CameraMount(), "bonnet_cabin")
    assert m.forward_m < 0 and m.height_m > 0
    near = cc.project(0.5, 2.0, m, W, H)
    far = cc.project(0.5, 20.0, m, W, H)
    # Same lateral offset looks smaller from further away
    assert near[0] - W / 2 > far[0] - W / 2 > 0
    # Behind the camera is not drawn
    assert cc.project(0.0, -2.5, m, W, H) is None


def test_yaw_moves_boresight():
    m = cc.CameraMount(height_m=0.0, yaw_deg=10.0)
    u, _ = cc.project(0.0, 10.0, m, W, H)
    assert u < W / 2                                      # camera turned right: target drifts left
    assert abs(cc.bearing_to_u(10.0, m, W) - W / 2) < 1e-6


def test_mount_round_trip_and_bad_values():
    m = cc.apply_preset(cc.CameraMount(), "beside")
    m2 = cc.CameraMount.from_dict(json.loads(json.dumps(m.as_dict())))
    assert m2 == m
    assert cc.CameraMount.from_dict({"hfov_deg": "abc", "height_m": 0.3}).height_m == 0.3


def test_nearest():
    idx = [(0.0, "a"), (0.1, "b"), (0.2, "c")]
    assert cc.nearest(idx, 0.14)[1] == "b" and cc.nearest(idx, 5)[1] == "c"
    assert cc.nearest([], 1) is None


def make_session(tmp_path, with_camera=True):
    """Radar frames of a wall plus a walker whose radar ID keeps changing,
    and camera frames on the same clock, as the visualizer would record."""
    rec = SessionRecorder(str(tmp_path))
    mount = cc.apply_preset(cc.CameraMount(), "tripod_behind").as_dict()
    path = rec.start(settings={}, camera={"index": 1, "mount": mount, "record_fps": 10} if with_camera else None)
    rec.stop()
    lines = [open(path, encoding="utf-8").readline()]
    rng, rid = 6.0, 10
    for k in range(60):
        t = k * 0.08
        rng -= 0.06
        if k % 12 == 0:
            rid += 1
        tracks = [{"T_ID": 1, "T_X": 0.4, "T_Y": 3.7, "T_Vx": 0, "T_Vy": 0}]
        if k % 5 != 3:
            tracks.append({"T_ID": rid, "T_X": -0.6, "T_Y": rng, "T_Vx": 0, "T_Vy": -0.75})
        pts = [{"D_X": tr["T_X"], "D_Y": tr["T_Y"], "Doppler": tr["T_Vy"]} for tr in tracks]
        lines.append(json.dumps({"t": t, "frame": {"Point_cloud": {"Detect_Points": pts},
                                                   "Tracked_obj": {"Track_Objects": tracks}}}) + "\n")
    with open(path, "w", encoding="utf-8") as f:
        f.writelines(lines)
    if with_camera:
        folder = rec.camera_folder(path)
        os.makedirs(folder)
        with open(os.path.join(folder, "frames.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "file"])
            for k in range(48):
                name = "%06d.jpg" % k
                cv2.imwrite(os.path.join(folder, name), np.full((H // 2, W // 2, 3), 60, np.uint8))
                w.writerow(["%.3f" % (k * 0.1 + 0.03), name])
    return path


def test_recording_header_points_at_camera_folder(tmp_path):
    path = make_session(tmp_path)
    header, frames = read_session(path)
    assert header["camera"]["mount"]["preset"] == "tripod_behind" and len(frames) == 60
    assert session_camera_folder(path, header).endswith("_cam")


def test_review_draws_overlays_and_keeps_one_id_for_the_walker(tmp_path):
    path = make_session(tmp_path)
    out, rows = session_review.review(path, truth="wall:3.7", video=True, log=lambda *_: None)
    assert len([f for f in os.listdir(out) if f.startswith("overlay_")]) == 48
    assert os.path.getsize(os.path.join(out, "review.mp4")) > 0
    walker = {r["id"] for r in rows if float(r["lateral_m"]) < 0}
    assert len(walker) == 1                    # stitched: radar IDs 11..15 are one object
    radar_ids = {i for r in rows if float(r["lateral_m"]) < 0 for i in r["radar_ids"].split()}
    assert len(radar_ids) >= 4


def test_review_without_stitching_shows_the_id_churn(tmp_path):
    path = make_session(tmp_path)
    _, rows = session_review.review(path, stitch=False, log=lambda *_: None)
    assert len({r["id"] for r in rows if float(r["lateral_m"]) < 0}) >= 4


def test_review_without_camera_still_writes_objects(tmp_path):
    path = make_session(tmp_path, with_camera=False)
    out, rows = session_review.review(path, log=lambda *_: None)
    assert rows and os.path.exists(os.path.join(out, "objects.csv"))


class FakeCapture:
    """Stands in for cv2.VideoCapture: a 30 fps camera."""
    def __init__(self, *args):
        self.n = 0

    def isOpened(self):
        return True

    def set(self, *args):
        return True

    def read(self):
        import time
        time.sleep(1 / 30)
        self.n += 1
        return True, np.full((240, 320, 3), self.n % 255, np.uint8)

    def release(self):
        pass


def test_worker_records_on_the_session_clock(tmp_path, monkeypatch):
    import time
    monkeypatch.setattr(cc.cv2, "VideoCapture", FakeCapture)
    worker = cc.CameraWorker(1, record_fps=10)
    assert worker.start()
    for _ in range(50):                                # wait for the first frame
        frame, _ = worker.latest()
        if frame is not None:
            break
        time.sleep(0.05)
    assert frame is not None and frame.shape == (240, 320, 3)
    t0 = time.monotonic()
    worker.start_recording(str(tmp_path / "cam"), t0)
    time.sleep(1.05)
    worker.stop_recording()
    worker.stop()
    index = cc.read_camera_index(str(tmp_path / "cam"))
    # ~10 fps for ~1 s; a slow CI runner may deliver fewer, never more
    assert 3 <= len(index) <= 12
    times = [t for t, _ in index]
    assert times == sorted(times) and all(0 <= t <= 1.5 for t in times)
    assert all(b - a >= 0.09 for a, b in zip(times, times[1:]))   # throttled to 10 fps
    assert all(os.path.exists(p) for _, p in index)
    assert worker.error is None and not worker.running
