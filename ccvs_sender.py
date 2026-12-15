# -*- coding: utf-8 -*-
"""
Send ego speed to the radar as J1939 CCVS from inside the visualizer.

The same frames tools/inject_vehicle_data.py sends, every 100 ms, on its own
handle to the CAN adapter. The processor sees them too (it enables local TX
echo), so they land in the raw log and drive the ego-speed readout.
"""

import os
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools"))

import can_source  # noqa: E402
from inject_vehicle_data import CCVS_ID, CCVS_PERIOD_S, encode_ccvs  # noqa: E402

MAX_SPEED_KMH = 250.0   # J1939 SPN 84 covers 0-250.996 km/h


class CcvsSender:
    """Background CCVS transmitter whose speed can be changed while running."""

    def __init__(self, source="kvaser", channel="0", bitrate=500000):
        self.source, self.channel, self.bitrate = source, channel, bitrate
        self._speed_mps = 0.0
        self._stop = threading.Event()
        self._thread = None
        self.sent = 0
        self.error = None

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def set_speed_kmh(self, kmh):
        self._speed_mps = max(0.0, min(float(kmh), MAX_SPEED_KMH)) / 3.6

    def start(self):
        """Open the adapter and start sending. Raises if it cannot open."""
        if self.running:
            return
        import can
        self._can = can
        self._bus = can_source.open_source(self.source, channel=self.channel,
                                           bitrate=self.bitrate)
        self.error = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="ccvs-sender", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._thread = None

    def _run(self):
        next_send = time.monotonic()
        try:
            while not self._stop.is_set():
                self._bus.send(self._can.Message(arbitration_id=CCVS_ID,
                                                 data=encode_ccvs(self._speed_mps),
                                                 is_extended_id=True))
                self.sent += 1
                next_send += CCVS_PERIOD_S
                self._stop.wait(max(0.0, next_send - time.monotonic()))
        except Exception as e:      # adapter unplugged, bus-off, ...
            self.error = str(e)
        finally:
            self._bus.shutdown()
