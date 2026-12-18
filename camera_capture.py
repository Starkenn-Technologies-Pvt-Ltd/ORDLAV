# -*- coding: utf-8 -*-
"""
USB camera for the visualizer: find cameras, describe where the camera sits
relative to the radar, project radar detections into the image, and record
frames on the same clock as the radar session so both can be analysed later.

Coordinates (same as the visualizer, origin at the radar):
    lateral  + right of the radar boresight, m
    range    + ahead along boresight, m
    height   + up, m
A camera mount is the camera's position in those coordinates plus its yaw
(+ turned right) and pitch (+ tilted down), and its horizontal field of view.
The radar measures no elevation, so targets are assumed at radar height
unless ``target_height_m`` says otherwise.

No Qt here: the GUI and the offline review tool both use this module.
"""

import csv
import math
import os
import threading
import time
from dataclasses import asdict, dataclass, fields

try:
    import cv2
except ImportError:          # the GUI reports this instead of failing to start
    cv2 = None


# ── Mount ────────────────────────────────────────────────────────────────

@dataclass
class CameraMount:
    preset: str = "above"
    forward_m: float = 0.0       # camera ahead (+) / behind (-) the radar
    lateral_m: float = 0.0       # camera right (+) / left (-) of the radar
    height_m: float = 0.10       # camera above (+) / below (-) the radar
    yaw_deg: float = 0.0         # + camera turned right of radar boresight
    pitch_deg: float = 0.0       # + camera tilted down
    hfov_deg: float = 70.0       # horizontal field of view of the lens
    target_height_m: float = 0.0  # assumed target height above the radar

    def as_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, values):
        mount = cls()
        for f in fields(cls):
            if f.name in (values or {}):
                try:
                    setattr(mount, f.name, str(values[f.name]) if f.name == "preset"
                            else float(values[f.name]))
                except (TypeError, ValueError):
                    pass
        mount.hfov_deg = max(20.0, min(mount.hfov_deg, 170.0))
        return mount


# key: (label, help, values). Values are starting points: measure your own
# set-up and edit the numbers.
PRESETS = {
    "above": ("Camera directly above the radar",
              "Bench: camera on top of the radar housing, looking the same way.",
              dict(forward_m=0.0, lateral_m=0.0, height_m=0.10, yaw_deg=0.0, pitch_deg=0.0)),
    "below": ("Camera directly below the radar",
              "Camera under the radar housing, looking the same way.",
              dict(forward_m=0.0, lateral_m=0.0, height_m=-0.10, yaw_deg=0.0, pitch_deg=0.0)),
    "beside": ("Camera beside the radar",
               "Same height, next to the radar. Set lateral: + right, - left.",
               dict(forward_m=0.0, lateral_m=-0.15, height_m=0.0, yaw_deg=0.0, pitch_deg=0.0)),
    "bonnet_cabin": ("Radar on bonnet / bumper, camera in cabin",
                     "Camera behind the windscreen. Measure: forward = - distance from radar back "
                     "to the camera, height = camera above the radar.",
                     dict(forward_m=-1.8, lateral_m=0.0, height_m=0.7, yaw_deg=0.0, pitch_deg=3.0)),
    "tripod_behind": ("Camera on a tripod behind the radar",
                      "Bench: camera behind and above the radar, looking over it.",
                      dict(forward_m=-0.5, lateral_m=0.0, height_m=0.3, yaw_deg=0.0, pitch_deg=2.0)),
    "custom": ("Custom position", "Enter the measured offsets.", {}),
}


def apply_preset(mount, key):
    mount.preset = key
    for name, value in PRESETS.get(key, PRESETS["custom"])[2].items():
        setattr(mount, name, value)
    return mount


def project(lateral, range_m, mount, width, height, target_height=None):
    """Pixel (u, v) of a radar detection, or None if it is behind the camera
    or outside the image."""
    th = mount.target_height_m if target_height is None else target_height
    dx = lateral - mount.lateral_m       # right
    dy = range_m - mount.forward_m       # ahead
    dz = th - mount.height_m             # up
    yaw, pitch = math.radians(mount.yaw_deg), math.radians(mount.pitch_deg)
    # Into the camera's frame: undo yaw (about up), then pitch (about right)
    right = dx * math.cos(yaw) - dy * math.sin(yaw)
    ahead = dx * math.sin(yaw) + dy * math.cos(yaw)
    fwd = ahead * math.cos(pitch) - dz * math.sin(pitch)
    up = ahead * math.sin(pitch) + dz * math.cos(pitch)
    if fwd <= 0.2:
        return None
    focal = (width / 2.0) / math.tan(math.radians(mount.hfov_deg) / 2.0)
    u = width / 2.0 + focal * right / fwd
    v = height / 2.0 - focal * up / fwd
    if not (-0.05 * width <= u <= 1.05 * width and -0.05 * height <= v <= 1.05 * height):
        return None
    return u, v


def bearing_to_u(azimuth_deg, mount, width):
    """Pixel column of a radar bearing (deg, + right) at long range."""
    a = math.radians(azimuth_deg - mount.yaw_deg)
    if abs(a) >= math.radians(89):
        return None
    focal = (width / 2.0) / math.tan(math.radians(mount.hfov_deg) / 2.0)
    return width / 2.0 + focal * math.tan(a)


# ── Finding cameras ──────────────────────────────────────────────────────

def _backend():
    return cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY


def list_cameras(max_index=6):
    """[{'index', 'width', 'height'}] for every camera that returns a frame.
    USB cameras usually follow the built-in one (index 0)."""
    if cv2 is None:
        return []
    found = []
    for index in range(max_index):
        cap = cv2.VideoCapture(index, _backend())
        try:
            if not cap.isOpened():
                continue
            ok, frame = cap.read()
            if ok and frame is not None:
                h, w = frame.shape[:2]
                found.append({"index": index, "width": w, "height": h})
        finally:
            cap.release()
    return found


def snapshot(index):
    """One frame (BGR numpy array) from a camera, or None."""
    if cv2 is None:
        return None
    cap = cv2.VideoCapture(index, _backend())
    try:
        frame = None
        for _ in range(5):               # let auto-exposure settle
            ok, img = cap.read()
            if ok:
                frame = img
        return frame
    finally:
        cap.release()


# ── Capture and recording ────────────────────────────────────────────────

class CameraWorker:
    """Grabs frames on a thread. ``latest()`` gives the newest frame for the
    live view; between ``start_recording`` and ``stop_recording`` frames are
    also saved as JPEGs with an index CSV of (t, file), t on the caller's
    clock (seconds since its own start, time.monotonic based)."""

    def __init__(self, index, width=1280, height=720, record_fps=10.0):
        self.index = index
        self.size = (width, height)
        self.record_fps = record_fps
        self.error = None
        self.frames_recorded = 0
        self._lock = threading.Lock()
        self._frame = None
        self._frame_t = None
        self._stop = threading.Event()
        self._rec = None
        self._thread = None

    def start(self):
        if cv2 is None:
            self.error = "OpenCV (cv2) is not installed"
            return False
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="camera", daemon=True)
        self._thread.start()
        return True

    def stop(self):
        self.stop_recording()
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._thread = None

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def latest(self):
        with self._lock:
            return (None if self._frame is None else self._frame.copy()), self._frame_t

    def start_recording(self, folder, t0):
        """Save frames into ``folder``; t is time.monotonic() - t0."""
        os.makedirs(folder, exist_ok=True)
        index = open(os.path.join(folder, "frames.csv"), "w", newline="", encoding="utf-8")
        writer = csv.writer(index)
        writer.writerow(["t", "file"])
        with self._lock:
            self._rec = {"folder": folder, "t0": t0, "index": index, "writer": writer,
                         "next": 0.0, "n": 0}
        self.frames_recorded = 0

    def stop_recording(self):
        with self._lock:
            rec, self._rec = self._rec, None
        if rec is not None:
            rec["index"].close()

    @property
    def recording(self):
        return self._rec is not None

    def _run(self):
        cap = cv2.VideoCapture(self.index, _backend())
        if not cap.isOpened():
            self.error = "camera %d could not be opened" % self.index
            return
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
        failures = 0
        try:
            while not self._stop.is_set():
                ok, frame = cap.read()
                now = time.monotonic()
                if not ok or frame is None:
                    failures += 1
                    if failures > 50:
                        self.error = "camera %d stopped sending frames" % self.index
                        return
                    time.sleep(0.05)
                    continue
                failures = 0
                self.error = None
                with self._lock:
                    self._frame, self._frame_t = frame, now
                    rec = self._rec
                if rec is not None:
                    t = now - rec["t0"]
                    if t >= rec["next"]:
                        rec["next"] = t + 1.0 / self.record_fps
                        name = "%06d.jpg" % rec["n"]
                        if cv2.imwrite(os.path.join(rec["folder"], name), frame,
                                       [cv2.IMWRITE_JPEG_QUALITY, 85]):
                            with self._lock:
                                if self._rec is rec:
                                    rec["writer"].writerow(["%.4f" % t, name])
                                    rec["n"] += 1
                                    if rec["n"] % 20 == 0:
                                        rec["index"].flush()
                            self.frames_recorded = rec["n"]
        finally:
            cap.release()


def read_camera_index(folder):
    """[(t, path)] from a recorded camera folder."""
    out = []
    path = os.path.join(folder, "frames.csv")
    if not os.path.exists(path):
        return out
    with open(path, newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            try:
                out.append((float(row["t"]), os.path.join(folder, row["file"])))
            except (KeyError, ValueError):
                continue
    return out


def nearest(index, t):
    """Entry of a sorted [(t, ...)] list closest to t, or None."""
    if not index:
        return None
    lo, hi = 0, len(index) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if index[mid][0] < t:
            lo = mid + 1
        else:
            hi = mid
    best = lo
    if lo > 0 and abs(index[lo - 1][0] - t) <= abs(index[lo][0] - t):
        best = lo - 1
    return index[best]
