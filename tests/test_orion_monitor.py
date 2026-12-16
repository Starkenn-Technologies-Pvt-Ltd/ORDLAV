"""Orion CAN decoders vs vectors packed by the firmware's own C code
(RaaS_MediumRange orion_fw/common/orion_can.c, branch orion-fw)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import orion_monitor as om  # noqa: E402


def h(s):
    return bytes.fromhex(s)


def test_frame_hdr():
    r = om.decode_frame_hdr(h("34120311d2045f11"))
    assert (r["frame"], r["n_tracks"], r["n_points"]) == (4660, 3, 17)
    assert r["proc_ms"] == pytest.approx(12.34)
    assert r["ego_kmh"] == 47.5
    assert om.flag_names(r["flags"], om.HDR_FLAGS) == "ego_valid|cfg_changed"


def test_status_and_diag():
    s = om.decode_status(h("0100100ef4250100"))
    assert s == {"fw": "0.1", "uptime_s": 3600, "temp_c": -12, "dsp_load_pct": 37,
                 "state": "running", "cal_status": 0}
    d = om.decode_diag(h("0314070002006308"))
    assert d["noise_floor_db"] == pytest.approx(51.23)
    assert (d["frames_dropped"], d["can_tx_dropped"], d["n_cfar_raw"], d["last_error"]) == (7, 2, 99, "dss_assert")


def test_track():
    t = om.decode_track(h("aad204517ffe04f9"))
    assert (t["id"], t["motion"], t["confidence"], t["age"]) == (42, "oncoming", 9, 15)
    assert (t["x"], t["y"], t["vx"], t["vy"]) == pytest.approx((12.34, -3.5, -1.25, 0.4))


def test_point():
    p = om.decode_point(h("700185ffe7453e35"))
    assert (p["range"], p["vel"], p["az_deg"], p["snr_db"], p["peak_db"]) == pytest.approx(
        (3.68, -1.23, -12.5, 17.25, 95.5))
    assert om.flag_names(p["flags"], om.DET_FLAGS) == "accepted|in_track"
    assert p["reject"] == "snr"


def test_cmd_roundtrip():
    pid, raw = om.parse_set("snr_near=11.5")
    assert (pid, raw) == (3, 115)
    payload = om.encode_cmd("set", pid, raw)
    assert len(payload) == 8 and payload[:2] == b"\x01\x03"
    ack = om.decode_ack(payload[:6] + b"\x00\x00")
    assert ack["param"] == "snr_near" and ack["value"] == pytest.approx(11.5) and ack["result"] == "ok"
    assert om.parse_set("ego_override=-0.01") == (17, -1)


def test_profile_assembly():
    a = om.ProfileAssembler()
    out = None
    for c in range(om.PROFILE_CHUNKS):
        out = a.add(bytes([c]) + bytes([c] * 7))
    assert len(out) == 256 and out[0] == 0 and out[7] == 0.5 and out[255] == 36 * 0.5


def test_dbg_frames_v02():
    # Packed as orion_mss.c send_dss_debug() does: little-endian fields.
    import struct
    d = struct.pack("<HHHBB", 1234, 1230, 1229, 6, 3)
    r = om.decode_dbg_dss(d)
    assert r == {"dss_frame_starts": 1234, "dss_frames_done": 1230, "dss_frames_sent": 1229,
                 "dss_stage": "detmatrix_dma", "dss_asserts": 3}
    d = struct.pack("<IHH", 315904, 0, 274)
    r = om.decode_dbg_assert(d)
    assert r == {"dss_chirps": 315904, "chirpcount_at_frame_start": 0, "assert_line": 274}
    assert om.decode_dbg_dss(bytes([0, 0, 0, 0, 0, 0, 0xFF, 0]))["dss_stage"] == "dss_not_started"


def test_dbg_timing_v03():
    import struct
    r = om.decode_dbg_timing(struct.pack("<HHHH", 4210, 35, 6012, 7))
    assert r == pytest.approx({"t_fft2d_ms": 42.10, "t_dma_wait_ms": 0.35, "t_backend_ms": 60.12,
                               "dss_overruns": 7})


def test_dbg_detect_v05():
    import struct
    r = om.decode_dbg_detect(struct.pack("<HHHH", 1234, 2500, 9000, 256))
    assert r == pytest.approx({"t_scan_ms": 12.34, "t_cands_ms": 25.0, "cfar_hits": 9000, "candidates": 256})
