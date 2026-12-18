# -*- coding: utf-8 -*-
"""
Record the frames the visualizer receives, and read them back for replay.

A recording is JSON Lines: a header line with the scene settings in force
when recording started, then one line per frame with the seconds since the
start. Replaying it shows exactly what was seen, without the radar, the CAN
adapter or the processor.
"""

import json
import os
import time
from datetime import datetime

FORMAT = "ordlav-session/1"


class SessionRecorder:
    def __init__(self, directory):
        self.directory = directory
        self._handle = None
        self.path = None
        self.frames = 0
        self._started = None

    @property
    def recording(self):
        return self._handle is not None

    @property
    def t0(self):
        """time.monotonic() at the start: the clock frame times count from."""
        return self._started

    def camera_folder(self, path=None):
        """Folder beside a recording where its camera frames go."""
        path = path or self.path
        return None if path is None else os.path.splitext(path)[0] + "_cam"

    def start(self, settings=None, camera=None):
        """camera: dict describing the camera and its mount, or None. Its
        frames are saved in camera_folder() on the same clock (t)."""
        os.makedirs(self.directory, exist_ok=True)
        self.path = os.path.join(
            self.directory, datetime.now().strftime("session_%Y%m%d_%H%M%S.jsonl"))
        self._handle = open(self.path, "w", encoding="utf-8")
        self._started = time.monotonic()
        self.frames = 0
        header = {"format": FORMAT, "started": datetime.now().isoformat(),
                  "settings": settings or {}}
        if camera:
            header["camera"] = dict(camera, folder=os.path.basename(self.camera_folder()))
        self._write(header)
        return self.path

    def add(self, frame):
        if self._handle is None:
            return
        self._write({"t": round(time.monotonic() - self._started, 4), "frame": frame})
        self.frames += 1

    def stop(self):
        if self._handle is not None:
            self._handle.close()
        self._handle = None
        return self.path

    def _write(self, record):
        self._handle.write(json.dumps(record, separators=(",", ":")) + "\n")
        # A crash or pulled cable must not cost the recording so far
        if self.frames % 25 == 0:
            self._handle.flush()


def read_session(path):
    """(header, [(t, frame), ...]) from a recording."""
    header, frames = {}, []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            record = json.loads(line)
            if "format" in record:
                header = record
            elif "frame" in record:
                frames.append((float(record.get("t", 0.0)), record["frame"]))
    if header.get("format") != FORMAT:
        raise ValueError(f"{path} is not an ORDLAV session recording")
    return header, frames


def session_camera_folder(path, header):
    """Absolute camera folder of a recording, or None if it has no camera."""
    camera = header.get("camera") or {}
    if not camera.get("folder"):
        return None
    folder = os.path.join(os.path.dirname(os.path.abspath(path)), camera["folder"])
    return folder if os.path.isdir(folder) else None
