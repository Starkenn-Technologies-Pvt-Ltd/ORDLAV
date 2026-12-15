# -*- coding: utf-8 -*-
"""
J1939 CCVS1 (PGN 65265) wheel-based vehicle speed: the frame the radar reads as
ego speed. One copy shared by the visualizer, the processor and
tools/inject_vehicle_data.py, so they cannot drift apart.
"""

# J1939 CCVS1, PGN 65265, source address 0x11 — a 29-bit extended identifier.
CCVS_ID = 0x18FEF111
CCVS_PERIOD_S = 0.1          # CCVS1 is a 100 ms message

# Firmware constants, reproduced exactly so the round-trip can be asserted.
KMH_PER_LSB = 0.00391        # ~1/256 km/h
MPS_PER_KMH = 0.278


def encode_ccvs(speed_mps):
    """J1939 CCVS frame carrying wheel-based vehicle speed in bytes 1-2."""
    kmh = speed_mps / MPS_PER_KMH
    raw = int(round(kmh / KMH_PER_LSB))
    raw = max(0, min(raw, 0xFFFF))
    data = bytearray(8)
    data[0] = 0xFF               # two-speed switch etc: not available
    data[1] = raw & 0xFF
    data[2] = (raw >> 8) & 0xFF
    for i in range(3, 8):
        data[i] = 0xFF           # J1939 "not available" for unused SPNs
    return bytes(data)


def decode_ccvs(data):
    """The firmware's decode: bytes 1-2, ~1/256 km/h per LSB, to m/s."""
    return ((data[1] | (data[2] << 8)) * KMH_PER_LSB) * MPS_PER_KMH
