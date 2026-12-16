# -*- coding: utf-8 -*-
"""
Live monitor and logger for the Orion firmware CAN protocol (v0.1).

The protocol is defined in RaaS_MediumRange/orion_fw/docs/CAN_PROTOCOL.md
(branch orion-fw). Every decoder here mirrors a C packer in
orion_fw/common/orion_can.c; keep the two in step.

    0x700 FRAME_HDR   0x701 STATUS (1 Hz)   0x702 DIAG (1 Hz)   0x703 CMD_ACK
    0x710 TRACK       0x720 POINT           0x730 RANGE_PROFILE 0x77F CMD (to radar)

Usage:
    python tools/orion_monitor.py                      # live from Kvaser ch 0, logs to captures/orion_<time>
    python tools/orion_monitor.py --log-dir ../captures/8_orion
    python tools/orion_monitor.py --set max_points_tx=128 --set debug_mask=3
    python tools/orion_monitor.py --get snr_near
    python tools/orion_monitor.py --reset-params
    python tools/orion_monitor.py --source replay:raw.csv  # replay a raw log

Files written to the log dir:
    orion_frames.csv   one row per FRAME_HDR
    orion_tracks.csv   one row per TRACK
    orion_points.csv   one row per POINT
    orion_status.csv   STATUS + DIAG
    orion_profile.csv  one row per complete range profile (bins in dB above 80 dB ref)
    orion_raw.csv      every Orion frame, hex (for re-decoding later)
"""

import argparse
import csv
import os
import struct
import sys
import time
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ID_FRAME_HDR = 0x700
ID_STATUS = 0x701
ID_DIAG = 0x702
ID_CMD_ACK = 0x703
ID_DBG_DSS = 0x704      # v0.2 debug (1 Hz)
ID_DBG_ASSERT = 0x705
ID_DBG_FILE = 0x706     # 0x706 chars 0-7, 0x707 chars 8-15
ID_DBG_TIMING = 0x708   # v0.3 DSS step timing (1 Hz)
ID_DBG_DETECT = 0x709   # v0.5 detector split timing + uncapped counts (1 Hz)
ID_TRACK = 0x710
ID_POINT = 0x720
ID_RANGE_PROFILE = 0x730
ID_CMD = 0x77F
ORION_IDS = {ID_FRAME_HDR, ID_STATUS, ID_DIAG, ID_CMD_ACK, ID_DBG_DSS, ID_DBG_ASSERT, ID_DBG_FILE,
             ID_DBG_FILE + 1, ID_DBG_TIMING, ID_DBG_DETECT, ID_TRACK, ID_POINT, ID_RANGE_PROFILE}

PEAK_REF_DB = 80.0
PROFILE_CHUNKS = 37
PROFILE_DB_PER_LSB = 0.5

HDR_FLAGS = {0: "ego_valid", 1: "pts_trunc", 2: "overrun", 3: "tx_overflow", 4: "cfg_changed"}
MOTION = {0: "stationary", 1: "away", 2: "oncoming", 3: "other"}
STATE = {0: "boot", 1: "running", 2: "rf_error", 3: "cal_failed", 4: "dsp_timeout"}
ERRORS = {0: "none", 1: "mmwave_init", 2: "mmwave_config", 3: "mmwave_start", 4: "mailbox",
          5: "can_init", 6: "can_bus_off", 7: "frame_overrun", 8: "dss_assert"}
REJECT = {0: "", 1: "min_range", 2: "max_range", 3: "snr", 4: "peak", 5: "fov", 6: "list_full"}
DET_FLAGS = {0: "accepted", 1: "moving", 2: "in_track", 3: "interp"}
CMD = {"set": 1, "get": 2, "reset": 3, "save": 4}
CMD_RESULT = {0: "ok", 1: "unknown_param", 2: "out_of_range(clamped)", 3: "unknown_cmd"}

# id: (name, unit, scale to engineering units)
PARAMS = {
    1: ("min_range", "m", 0.01), 2: ("max_range", "m", 0.01),
    3: ("snr_near", "dB", 0.1), 4: ("snr_mid", "dB", 0.1), 5: ("snr_far", "dB", 0.1),
    6: ("zone1_end", "m", 0.01), 7: ("zone2_end", "m", 0.01),
    8: ("peak_gate", "dB above 80", 0.1), 9: ("peak_gate_range", "m", 0.01),
    10: ("cfar_guard", "bins", 1), 11: ("cfar_win", "bins", 1),
    12: ("max_azimuth", "deg", 0.1), 13: ("stationary_tol", "m/s", 0.01),
    14: ("debug_mask", "bits", 1), 15: ("profile_every", "frames", 1),
    16: ("max_points_tx", "count", 1), 17: ("ego_override", "m/s (-1 = CAN)", 0.01),
    18: ("trk_confirm", "frames", 1), 19: ("trk_delete", "frames", 1),
}
PARAM_BY_NAME = {v[0]: k for k, v in PARAMS.items()}


# ----------------------------------------------------------------- bit helpers
def get_bits(data, start, length):
    value = int.from_bytes(bytes(data[:8]).ljust(8, b"\0"), "little")
    return (value >> start) & ((1 << length) - 1)


def get_sbits(data, start, length):
    v = get_bits(data, start, length)
    if v & (1 << (length - 1)):
        v -= 1 << length
    return v


def flag_names(value, table):
    return "|".join(name for bit, name in table.items() if value & (1 << bit))


# ------------------------------------------------------------------- decoders
def decode_frame_hdr(d):
    ego = get_bits(d, 48, 8)
    return {
        "frame": get_bits(d, 0, 16),
        "n_tracks": get_bits(d, 16, 8),
        "n_points": get_bits(d, 24, 8),
        "proc_ms": get_bits(d, 32, 16) * 0.01,
        "ego_kmh": None if ego == 255 else ego * 0.5,
        "flags": get_bits(d, 56, 8),
    }


def decode_status(d):
    temp = get_sbits(d, 32, 8)
    fw = get_bits(d, 0, 16)
    return {
        "fw": "%d.%d" % (fw >> 8, fw & 0xFF),
        "uptime_s": get_bits(d, 16, 16),
        "temp_c": None if temp == -128 else temp,
        "dsp_load_pct": get_bits(d, 40, 8),
        "state": STATE.get(get_bits(d, 48, 8), str(get_bits(d, 48, 8))),
        "cal_status": get_bits(d, 56, 8),
    }


def decode_diag(d):
    return {
        "noise_floor_db": get_bits(d, 0, 16) * 0.01,
        "frames_dropped": get_bits(d, 16, 16),
        "can_tx_dropped": get_bits(d, 32, 16),
        "n_cfar_raw": get_bits(d, 48, 8),
        "last_error": ERRORS.get(get_bits(d, 56, 8), str(get_bits(d, 56, 8))),
    }


DSS_STAGE = {0: "init", 1: "idle", 2: "frame_start", 3: "chirp", 4: "wait_chirps", 5: "fft2d",
             6: "detmatrix_dma", 7: "backend", 8: "output", 9: "mailbox", 0xFF: "dss_not_started"}


def decode_dbg_dss(d):
    return {
        "dss_frame_starts": get_bits(d, 0, 16),
        "dss_frames_done": get_bits(d, 16, 16),
        "dss_frames_sent": get_bits(d, 32, 16),
        "dss_stage": DSS_STAGE.get(get_bits(d, 48, 8), str(get_bits(d, 48, 8))),
        "dss_asserts": get_bits(d, 56, 8),
    }


def decode_dbg_assert(d):
    return {
        "dss_chirps": get_bits(d, 0, 32),
        "chirpcount_at_frame_start": get_bits(d, 32, 16),
        "assert_line": get_bits(d, 48, 16),
    }


def decode_dbg_timing(d):
    return {
        "t_fft2d_ms": get_bits(d, 0, 16) * 0.01,
        "t_dma_wait_ms": get_bits(d, 16, 16) * 0.01,
        "t_backend_ms": get_bits(d, 32, 16) * 0.01,
        "dss_overruns": get_bits(d, 48, 16),
    }


def decode_dbg_detect(d):
    return {
        "t_scan_ms": get_bits(d, 0, 16) * 0.01,
        "t_cands_ms": get_bits(d, 16, 16) * 0.01,
        "cfar_hits": get_bits(d, 32, 16),
        "candidates": get_bits(d, 48, 16),
    }


def decode_track(d):
    return {
        "id": get_bits(d, 0, 6),
        "motion": MOTION[get_bits(d, 6, 2)],
        "x": get_sbits(d, 8, 16) * 0.01,
        "y": get_sbits(d, 24, 12) * 0.02,
        "vx": get_sbits(d, 36, 12) * 0.05,
        "vy": get_sbits(d, 48, 8) * 0.1,
        "confidence": get_bits(d, 56, 4),
        "age": get_bits(d, 60, 4),
    }


def decode_point(d):
    return {
        "range": get_bits(d, 0, 16) * 0.01,
        "vel": get_sbits(d, 16, 16) * 0.01,
        "az_deg": get_sbits(d, 32, 8) * 0.5,
        "snr_db": get_bits(d, 40, 8) * 0.25,
        "peak_db": get_bits(d, 48, 8) * 0.25 + PEAK_REF_DB,
        "flags": get_bits(d, 56, 4),
        "reject": REJECT.get(get_bits(d, 60, 4), str(get_bits(d, 60, 4))),
    }


def decode_ack(d):
    pid = d[1]
    raw = struct.unpack_from("<i", bytes(d), 2)[0]
    name, unit, scale = PARAMS.get(pid, ("#%d" % pid, "", 1))
    return {
        "cmd": {v: k for k, v in CMD.items()}.get(d[0], str(d[0])),
        "param": name, "raw": raw, "value": raw * scale, "unit": unit,
        "result": CMD_RESULT.get(d[6], str(d[6])),
    }


def encode_cmd(cmd, param_id=0, raw_value=0):
    return bytes([CMD[cmd], param_id & 0xFF]) + struct.pack("<i", int(raw_value)) + b"\0\0"


def parse_param(text):
    """'snr_near' or '3' -> id."""
    if text.isdigit():
        pid = int(text)
    else:
        pid = PARAM_BY_NAME.get(text)
    if pid not in PARAMS:
        raise SystemExit("Unknown parameter %r. Known: %s" % (text, ", ".join(PARAM_BY_NAME)))
    return pid


def parse_set(text):
    """'snr_near=11.5' -> (3, 115). Value in engineering units (see PARAMS)."""
    name, _, value = text.partition("=")
    pid = parse_param(name.strip())
    scale = PARAMS[pid][2]
    return pid, int(round(float(value) / scale))


class ProfileAssembler:
    """Collects the 37 chunks of 0x730 into 259 bins (256 used)."""

    def __init__(self):
        self.chunks = {}

    def add(self, d):
        chunk = d[0]
        if chunk >= PROFILE_CHUNKS:
            return None
        if chunk == 0:
            self.chunks = {}
        self.chunks[chunk] = bytes(d[1:8])
        if chunk == PROFILE_CHUNKS - 1 and len(self.chunks) == PROFILE_CHUNKS:
            bins = b"".join(self.chunks[i] for i in range(PROFILE_CHUNKS))
            self.chunks = {}
            return [b * PROFILE_DB_PER_LSB for b in bins[:256]]
        return None


# ------------------------------------------------------------------ live mode
class Logger:
    def __init__(self, log_dir):
        os.makedirs(log_dir, exist_ok=True)
        self.dir = log_dir
        self.files = {}
        self.writers = {}

    def write(self, name, row):
        if name not in self.writers:
            f = open(os.path.join(self.dir, "orion_%s.csv" % name), "w", newline="")
            w = csv.DictWriter(f, fieldnames=list(row.keys()))
            w.writeheader()
            self.files[name], self.writers[name] = f, w
        self.writers[name].writerow(row)

    def flush(self):
        for f in self.files.values():
            f.flush()

    def close(self):
        for f in self.files.values():
            f.close()


def send_and_wait_ack(bus, can_mod, payload, timeout=1.0):
    bus.send(can_mod.Message(arbitration_id=ID_CMD, is_extended_id=False, data=payload))
    end = time.time() + timeout
    while time.time() < end:
        msg = bus.recv(timeout=0.1)
        if msg is not None and not msg.is_extended_id and msg.arbitration_id == ID_CMD_ACK:
            return decode_ack(msg.data)
    return None


def run(args):
    import can
    import can_source

    bus = can_source.open_source(args.source, channel=args.channel, bitrate=args.bitrate)
    try:
        commands = []
        if args.reset_params:
            commands.append(encode_cmd("reset"))
        for item in args.set or []:
            pid, raw = parse_set(item)
            commands.append(encode_cmd("set", pid, raw))
        for item in args.get or []:
            commands.append(encode_cmd("get", parse_param(item)))
        for payload in commands:
            ack = send_and_wait_ack(bus, can, payload)
            print("ACK:", ack if ack else "none within 1 s (is the Orion firmware running?)")
        if commands and not args.monitor:
            return 0

        log_dir = args.log_dir or os.path.join(
            os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
            "captures", "orion_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
        log = Logger(log_dir)
        print("Logging to", log_dir)
        profile = ProfileAssembler()
        hdr = None
        last_print = time.time()
        stats = {"frames": 0, "tracks": 0, "points": 0, "accepted": 0, "gaps": 0}
        last_status = {}
        dbg_file = [b"", b""]
        prev_frame = None
        deadline = time.time() + args.duration if args.duration else None
        while deadline is None or time.time() < deadline:
            msg = bus.recv(timeout=0.2)
            now = time.time()
            if msg is not None and not msg.is_extended_id and msg.arbitration_id in ORION_IDS:
                d = bytes(msg.data)
                t = msg.timestamp or now
                log.write("raw", {"t": "%.6f" % t, "id": "%03X" % msg.arbitration_id, "data": d.hex()})
                mid = msg.arbitration_id
                if mid == ID_FRAME_HDR:
                    hdr = decode_frame_hdr(d)
                    if prev_frame is not None and hdr["frame"] != (prev_frame + 1) & 0xFFFF:
                        stats["gaps"] += 1
                    prev_frame = hdr["frame"]
                    stats["frames"] += 1
                    row = dict(t="%.6f" % t, **hdr)
                    row["flags"] = flag_names(hdr["flags"], HDR_FLAGS)
                    log.write("frames", row)
                elif mid == ID_TRACK:
                    tr = decode_track(d)
                    stats["tracks"] += 1
                    log.write("tracks", dict(t="%.6f" % t, frame=hdr["frame"] if hdr else "", **tr))
                elif mid == ID_POINT:
                    p = decode_point(d)
                    stats["points"] += 1
                    stats["accepted"] += 1 if p["flags"] & 1 else 0
                    row = dict(t="%.6f" % t, frame=hdr["frame"] if hdr else "", **p)
                    row["flags"] = flag_names(p["flags"], DET_FLAGS)
                    log.write("points", row)
                elif mid == ID_RANGE_PROFILE:
                    bins = profile.add(d)
                    if bins is not None:
                        row = {"t": "%.6f" % t, "frame": hdr["frame"] if hdr else ""}
                        row.update({"b%03d" % i: "%.1f" % v for i, v in enumerate(bins)})
                        log.write("profile", row)
                elif mid in (ID_STATUS, ID_DIAG):
                    last_status.update(decode_status(d) if mid == ID_STATUS else decode_diag(d))
                    kind = "status" if mid == ID_STATUS else "diag"
                    log.write(kind, dict(t="%.6f" % t,
                                         **(decode_status(d) if mid == ID_STATUS else decode_diag(d))))
                elif mid in (ID_DBG_DSS, ID_DBG_ASSERT):
                    row = decode_dbg_dss(d) if mid == ID_DBG_DSS else decode_dbg_assert(d)
                    last_status.update(row)
                    log.write("dbg_dss" if mid == ID_DBG_DSS else "dbg_assert", dict(t="%.6f" % t, **row))
                elif mid in (ID_DBG_TIMING, ID_DBG_DETECT):
                    row = decode_dbg_timing(d) if mid == ID_DBG_TIMING else decode_dbg_detect(d)
                    last_status.update(row)
                    log.write("dbg_timing" if mid == ID_DBG_TIMING else "dbg_detect",
                              dict(t="%.6f" % t, **row))
                elif mid in (ID_DBG_FILE, ID_DBG_FILE + 1):
                    dbg_file[mid - ID_DBG_FILE] = bytes(d)
                    if mid == ID_DBG_FILE + 1:
                        name = b"".join(dbg_file).split(b"\0")[0].decode("ascii", "replace")
                        last_status["assert_file"] = name or "-"
                elif mid == ID_CMD_ACK:
                    print("ACK:", decode_ack(d))
            if now - last_print >= 1.0:
                last_print = now
                log.flush()
                print("%s frames %3d gaps %d | tracks %4d points %4d (accepted %4d) | %s" % (
                    datetime.now().strftime("%H:%M:%S"), stats["frames"], stats["gaps"],
                    stats["tracks"], stats["points"], stats["accepted"],
                    " ".join("%s=%s" % kv for kv in last_status.items())))
                stats = dict.fromkeys(stats, 0)
        log.close()
    finally:
        bus.shutdown()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", default=None, help="kvaser (default), socketcan, replay:<file.csv>")
    ap.add_argument("--channel", default="0")
    ap.add_argument("--bitrate", type=int, default=500000)
    ap.add_argument("--log-dir", default=None)
    ap.add_argument("--duration", type=float, default=None, help="seconds; default runs until Ctrl+C")
    ap.add_argument("--set", action="append", metavar="NAME=VALUE",
                    help="set a parameter in engineering units, e.g. snr_near=11.5 (repeatable)")
    ap.add_argument("--get", action="append", metavar="NAME")
    ap.add_argument("--reset-params", action="store_true")
    ap.add_argument("--monitor", action="store_true", help="keep monitoring after sending commands")
    ap.add_argument("--list-params", action="store_true")
    args = ap.parse_args(argv)
    if args.list_params:
        for pid, (name, unit, scale) in PARAMS.items():
            print("%2d %-16s %s (x%g)" % (pid, name, unit, scale))
        return 0
    try:
        return run(args)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
