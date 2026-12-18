# -*- coding: utf-8 -*-
"""
Draw the radar scene on a camera image: detections with range and angle,
stitched objects with ID, range, angle and speed, 10 degree bearing guides
and a top-down inset. Used by the live camera window and by
tools/session_review.py, so both show the same picture.

Works on a BGR numpy image (OpenCV). Colours are BGR.
"""

import math

import cv2

from camera_capture import bearing_to_u, project

MOVING = (40, 140, 255)       # orange
STATIC = (230, 200, 60)       # cyan-blue
GHOST = (150, 150, 150)
OUTSIDE = (120, 120, 120)
GUIDE = (200, 200, 200)
TEXT_BG = (20, 20, 20)


def _label(img, text, x, y, colour, scale=0.5, taken=None):
    """Text on a dark box; moves down to avoid labels already placed."""
    (w, h), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    x = int(max(2, min(x, img.shape[1] - w - 4)))
    y = int(max(h + 4, min(y, img.shape[0] - 4)))
    if taken is not None:
        for _ in range(12):
            box = (x, y - h - 3, x + w + 4, y + base + 1)
            if not any(box[0] < b[2] and b[0] < box[2] and box[1] < b[3] and b[1] < box[3]
                       for b in taken):
                break
            y += h + 6
        taken.append((x, y - h - 3, x + w + 4, y + base + 1))
    cv2.rectangle(img, (x - 2, y - h - 3), (x + w + 4, y + base + 1), TEXT_BG, -1)
    cv2.putText(img, text, (x + 1, y), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 1, cv2.LINE_AA)


def draw_guides(img, mount):
    h, w = img.shape[:2]
    for az in range(-60, 61, 10):
        u = bearing_to_u(az, mount, w)
        if u is None or not 0 <= u < w:
            continue
        u = int(u)
        cv2.line(img, (u, 0), (u, h), GUIDE, 1 if az else 2, cv2.LINE_AA)
        cv2.putText(img, "%+d" % az if az else "0", (u + 3, 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, GUIDE, 1, cv2.LINE_AA)


def _box_px(range_m, mount, w, metres=0.6):
    focal = (w / 2.0) / math.tan(math.radians(mount.hfov_deg) / 2.0)
    return int(max(10, min(220, focal * metres / max(range_m - mount.forward_m, 0.3))))


def draw_scene(img, scene, mount, show_ghosts=True):
    """Points, objects and outside-limit objects of a SceneModel."""
    h, w = img.shape[:2]
    taken = []
    for p in scene.points:
        if p.get('ghost') and not show_ghosts:
            continue
        uv = project(p['lateral'], p['range'], mount, w, h)
        if uv is None:
            continue
        colour = GHOST if p.get('ghost') else (MOVING if p['moving'] else STATIC)
        c = (int(uv[0]), int(uv[1]))
        if p.get('ghost'):
            cv2.circle(img, c, 5, colour, 1, cv2.LINE_AA)
        else:
            cv2.circle(img, c, 6, colour, -1, cv2.LINE_AA)
            cv2.circle(img, c, 7, (0, 0, 0), 1, cv2.LINE_AA)
            _label(img, "%.2f m %+.1f deg" % (p['radial'], p['azimuth']),
                   c[0] + 8, c[1] + 18, colour, 0.42, taken)

    for o in getattr(scene, 'outside', []):
        uv = project(o['lateral'], o['range'], mount, w, h)
        if uv is None:
            continue
        s = _box_px(o['range'], mount, w)
        c = (int(uv[0]), int(uv[1]))
        cv2.rectangle(img, (c[0] - s // 2, c[1] - s), (c[0] + s // 2, c[1] + s // 3), OUTSIDE, 1)
        _label(img, "ID %s %.1f m outside limit" % (o['id'], o['radial']),
               c[0] - s // 2, c[1] - s - 6, OUTSIDE, 0.45, taken)

    for o in scene.objects:
        uv = project(o['lateral'], o['range'], mount, w, h)
        if uv is None:
            continue
        colour = MOVING if o['moving'] else STATIC
        s = _box_px(o['range'], mount, w)
        c = (int(uv[0]), int(uv[1]))
        thick = 1 if o.get('coasting') else 2
        cv2.rectangle(img, (c[0] - s // 2, c[1] - s), (c[0] + s // 2, c[1] + s // 3), colour, thick)
        text = "ID %s  %.2f m  %+.1f deg  %.1f m/s" % (o['id'], o['radial'], o['azimuth'],
                                                    o['ground_speed'])
        if o.get('ttc') is not None:
            text += "  TTC %.1f s" % o['ttc']
        if o.get('coasting'):
            text += "  coasting"
        _label(img, text, c[0] - s // 2, c[1] - s - 6, colour, 0.5, taken)


def draw_bev(img, scene, max_range=10.0, size=None, truth=()):
    """Top-down inset in the bottom-right corner: 1 m grid, +-60 deg FOV,
    points and objects. ``truth``: [(label, range_m)] tape references."""
    h, w = img.shape[:2]
    size = size or int(min(h, w) * 0.42)
    x0, y0 = w - size - 8, h - size - 8
    panel = img[y0:y0 + size, x0:x0 + size]
    panel[:] = (panel * 0.25).astype(panel.dtype)
    scale = (size - 20) / max_range
    ox, oy = size // 2, size - 10

    def px(lat, rng):
        return int(ox + lat * scale), int(oy - rng * scale)

    for r in range(1, int(max_range) + 1):
        cv2.circle(panel, (ox, oy), int(r * scale), (70, 70, 70), 1, cv2.LINE_AA)
        if r % 2 == 0 or max_range <= 6:
            cv2.putText(panel, "%d" % r, (ox + 3, oy - int(r * scale) + 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (150, 150, 150), 1, cv2.LINE_AA)
    for a in (-60, 60):
        e = px(max_range * math.sin(math.radians(a)), max_range * math.cos(math.radians(a)))
        cv2.line(panel, (ox, oy), e, (90, 90, 90), 1, cv2.LINE_AA)
    for label, rng in truth:
        y = oy - int(rng * scale)
        for xx in range(0, size, 8):
            cv2.line(panel, (xx, y), (xx + 4, y), (80, 220, 80), 1)
        cv2.putText(panel, "%s %.2f" % (label, rng), (4, y - 3),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (80, 220, 80), 1, cv2.LINE_AA)
    for p in scene.points:
        if p['range'] <= max_range:
            colour = GHOST if p.get('ghost') else (MOVING if p['moving'] else STATIC)
            cv2.circle(panel, px(p['lateral'], p['range']), 3, colour, -1, cv2.LINE_AA)
    for o in scene.objects:
        if o['range'] <= max_range:
            c = px(o['lateral'], o['range'])
            colour = MOVING if o['moving'] else STATIC
            cv2.rectangle(panel, (c[0] - 6, c[1] - 6), (c[0] + 6, c[1] + 6), colour, 1)
            cv2.putText(panel, str(o['id']), (c[0] + 8, c[1] + 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, colour, 1, cv2.LINE_AA)
    cv2.rectangle(img, (x0, y0), (x0 + size, y0 + size), (120, 120, 120), 1)
    cv2.putText(img, "top view, m", (x0 + 4, y0 + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                (200, 200, 200), 1, cv2.LINE_AA)


def draw_all(img, scene, mount, header=None, bev_range=10.0, truth=()):
    draw_guides(img, mount)
    draw_scene(img, scene, mount, show_ghosts=scene.config.show_ghosts)
    draw_bev(img, scene, bev_range, truth=truth)
    if header:
        _label(img, header, 6, img.shape[0] - 8, (230, 230, 230), 0.5)
    return img
