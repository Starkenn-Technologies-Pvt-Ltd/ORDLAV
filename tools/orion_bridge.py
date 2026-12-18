# -*- coding: utf-8 -*-
"""
Bridge the Orion firmware's CAN output (0x700-0x77F) to the existing visualizer.

The visualizer (Orion_Radar_Visualizer_v1.4.py) reads newline-delimited JSON
frames from the CAN processor on localhost:5001, in the original firmware's
layout. This tool reads Orion frames from the Kvaser instead, converts each
radar frame to that layout and serves it on the same port, so the visualizer
runs unchanged:

    python tools/orion_bridge.py                 # accepted points + tracks
    python tools/orion_bridge.py --all-points    # also SNR/FOV-rejected points
    python Orion_Radar_Visualizer_v1.4.py

Coordinates: Orion sends azimuth positive to the LEFT and tracks as x ahead,
y left. The visualizer wants D_X/T_X lateral positive to the RIGHT and
D_Y/T_Y range along boresight, so lateral values are negated here.
Only one CAN reader per channel is needed; the Kvaser driver allows several.
"""

import argparse
import json
import math
import os
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import orion_monitor as om  # noqa: E402

HOST, PORT = "127.0.0.1", 5001


class Clients:
    def __init__(self):
        self.lock = threading.Lock()
        self.socks = []

    def add(self, s):
        with self.lock:
            self.socks.append(s)

    def send(self, line):
        data = (line + "\n").encode("utf-8")
        with self.lock:
            for s in list(self.socks):
                try:
                    s.sendall(data)
                except OSError:
                    self.socks.remove(s)
                    s.close()

    def count(self):
        with self.lock:
            return len(self.socks)


def to_frame(hdr, points, tracks, all_points):
    pts = []
    for p in points:
        if p["reject"] and not all_points:
            continue
        az = math.radians(p["az_deg"])
        pts.append({
            "D_X": round(-p["range"] * math.sin(az), 3),
            "D_Y": round(p["range"] * math.cos(az), 3),
            "Doppler": round(p["vel"], 3),
            "Peak": round(p["peak_db"], 1),
            "SNR": round(p["snr_db"], 1),
            "Reject": p["reject"],
        })
    trk = []
    for t in tracks:
        trk.append({
            "T_ID": t["id"],
            "T_X": round(-t["y"], 3),
            "T_Y": round(t["x"], 3),
            "T_Vx": round(-t["vy"], 3),
            "T_Vy": round(t["vx"], 3),
            "T_SX": 0.5, "T_SY": 0.5,
            "Motion": t["motion"],
        })
    frame = {
        "Frame_no": hdr["frame"] if hdr else None,
        "Point_cloud": {"Detect_Points": pts},
        "Tracked_obj": {"Track_Objects": trk},
    }
    if hdr and hdr.get("ego_kmh") is not None:
        frame["ego_speed"] = {"ego_speed": hdr["ego_kmh"] / 3.6, "source": "CCVS"}
    return frame


def run(channel=0, bitrate=500000, all_points=False, stop=None, log=print):
    """Read Orion frames from the Kvaser and serve them on localhost:5001
    until ``stop`` (a threading.Event) is set. Keeps retrying while the
    adapter or its driver is missing, so a GUI using it can start without
    hardware. Raises OSError if the port is already taken."""
    import can
    stop = stop or threading.Event()
    clients = Clients()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((HOST, PORT))          # fails here, before any thread starts
    srv.listen(4)

    def accept():
        while not stop.is_set():
            conn, addr = srv.accept()
            log("visualizer connected from %s:%d" % addr)
            clients.add(conn)
    threading.Thread(target=accept, daemon=True).start()

    def open_bus():
        while not stop.is_set():
            try:
                return can.Bus(interface="kvaser", channel=channel, bitrate=bitrate)
            except Exception as ex:  # adapter unplugged or driver missing: keep trying
                log("Kvaser open failed (%s), retrying in 2 s" % ex)
                stop.wait(2)
        return None

    def close(bus):
        try:
            bus.shutdown()
        except Exception:
            pass

    bus = open_bus()
    if bus is None:
        return
    log("orion_bridge: Kvaser ch %d -> localhost:%d (%s points)" % (
        channel, PORT, "all" if all_points else "accepted"))

    hdr, points, tracks = None, [], []
    n_frames, last_stat, last_keep = 0, time.time(), time.time()
    last_rx = time.time()
    try:
        while not stop.is_set():
            try:
                msg = bus.recv(0.2)
            except can.CanError as ex:
                # USB drop or driver error: close, reopen, carry on serving the visualizer.
                log("CAN error (%s), reopening Kvaser" % ex)
                close(bus)
                stop.wait(1)
                bus = open_bus()
                if bus is None:
                    return
                hdr, points, tracks = None, [], []
                continue
            now = time.time()
            if now - last_keep > 1.0:
                clients.send(json.dumps({"_keepalive": 1}))
                last_keep = now
            if now - last_stat > 5.0:
                log("frames %d, clients %d" % (n_frames, clients.count()))
                last_stat = now
            if msg is not None:
                last_rx = now
            elif now - last_rx > 3.0:
                # A handle opened while the adapter was replugged can stay silent
                # without raising; reopen it.
                log("no CAN traffic for 3 s, reopening Kvaser")
                close(bus)
                bus = open_bus()
                if bus is None:
                    return
                last_rx = time.time()
                continue
            if msg is None or msg.is_error_frame or msg.is_extended_id:
                continue
            mid, d = msg.arbitration_id, bytes(msg.data)
            if mid == om.ID_FRAME_HDR:
                # The header starts a frame: ship the previous one.
                if hdr is not None:
                    clients.send(json.dumps(to_frame(hdr, points, tracks, all_points)))
                    n_frames += 1
                hdr, points, tracks = om.decode_frame_hdr(d), [], []
            elif mid == om.ID_POINT:
                points.append(om.decode_point(d))
            elif mid == om.ID_TRACK:
                tracks.append(om.decode_track(d))
    finally:
        close(bus)
        try:
            srv.close()
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--channel", type=int, default=0)
    ap.add_argument("--bitrate", type=int, default=500000)
    ap.add_argument("--all-points", action="store_true", help="also send rejected points")
    args = ap.parse_args()
    try:
        run(args.channel, args.bitrate, args.all_points,
            log=lambda text: print(text, flush=True))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
