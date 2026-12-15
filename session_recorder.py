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

    def start(self, settings=None):
        os.makedirs(self.directory, exist_ok=True)
        self.path = os.path.join(
            self.directory, datetime.now().strftime("session_%Y%m%d_%H%M%S.jsonl"))
        self._handle = open(self.path, "w", encoding="utf-8")
        self._started = time.monotonic()
        self.frames = 0
        self._write({"format": FORMAT, "started": datetime.now().isoformat(),
                     "settings": settings or {}})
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
