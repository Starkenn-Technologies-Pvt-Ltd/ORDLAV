# -*- coding: utf-8 -*-
"""
Review a recorded session against its camera frames.

The visualizer's RECORD saves the radar frames (session_*.jsonl) and, when a
camera is set up, the camera frames beside it (session_*_cam/) on the same
clock, with where the camera was mounted. This tool replays the radar frames
through the same scene model as the visualizer (frame stitching included)
and, for every camera frame, draws the radar detections and objects on it,
with a top-down inset:

    python tools/session_review.py recordings/session_20261218_101500.jsonl
    python tools/session_review.py SESSION.jsonl --truth "wall:3.7" --video
    python tools/session_review.py SESSION.jsonl --yaw 2 --hfov 65   # fix the mount

Writes, in SESSION_review/:
    overlay_NNNNNN.jpg   camera frame + radar overlay
    review.mp4           the same as a video (--video)
    objects.csv          every object in every camera frame: time, ID, radar IDs,
                         range, angle, speed, coasting
and prints a summary per object ID.
"""

import argparse
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import cv2  # noqa: E402

import camera_capture as cc  # noqa: E402
import camera_overlay  # noqa: E402
from scene_model import SceneConfig, SceneModel  # noqa: E402
from session_recorder import read_session, session_camera_folder  # noqa: E402


def parse_truth(text):
    out = []
    for part in (text or "").split(","):
        if ":" in part:
            name, value = part.split(":", 1)
            try:
                out.append((name.strip(), float(value)))
            except ValueError:
                pass
    return out


def review(path, out=None, truth="", bev_range=10.0, every=1, video=False,
           stitch=None, mount_overrides=None, log=print):
    header, frames = read_session(path)
    out = out or os.path.splitext(path)[0] + "_review"
    os.makedirs(out, exist_ok=True)

    config = SceneConfig.from_dict(header.get("settings") or {})
    if stitch is not None:
        config.stitch_enabled = stitch
    scene = SceneModel(config=config)

    camera = header.get("camera") or {}
    mount = cc.CameraMount.from_dict(camera.get("mount"))
    for name, value in (mount_overrides or {}).items():
        if value is not None:
            setattr(mount, name, value)
    folder = session_camera_folder(path, header)
    cam_index = cc.read_camera_index(folder) if folder else []
    if not cam_index:
        log("No camera frames in this recording: writing objects.csv only.")
        # One row set per radar frame instead
        cam_index = [(t, None) for t, _ in frames]

    tape = parse_truth(truth)
    writer = None
    rows = []
    fi = 0
    n_img = 0
    for k, (t_cam, jpg) in enumerate(cam_index):
        # Advance the radar to this camera frame
        radar_t = None
        while fi < len(frames) and frames[fi][0] <= t_cam:
            scene.update(frames[fi][1])
            radar_t = frames[fi][0]
            fi += 1
        if fi > 0:
            radar_t = frames[fi - 1][0]
        for o in scene.objects:
            rows.append({"cam_t": "%.3f" % t_cam,
                         "radar_t": "" if radar_t is None else "%.3f" % radar_t,
                         "id": o["id"], "radar_ids": " ".join(str(i) for i in o.get("fw_ids", [])),
                         "range_m": "%.3f" % o["radial"], "azimuth_deg": "%.2f" % o["azimuth"],
                         "lateral_m": "%.3f" % o["lateral"], "forward_m": "%.3f" % o["range"],
                         "ground_speed_mps": "%.2f" % o["ground_speed"],
                         "moving": int(o["moving"]), "coasting": int(bool(o.get("coasting"))),
                         "camera_file": os.path.basename(jpg) if jpg else ""})
        if jpg is None or k % every:
            continue
        img = cv2.imread(jpg)
        if img is None:
            continue
        lag = "" if radar_t is None else "  radar %+.0f ms" % ((radar_t - t_cam) * 1000)
        camera_overlay.draw_all(
            img, scene, mount, bev_range=bev_range, truth=tape,
            header="t %.2f s%s  stitch %s  mount %s" % (
                t_cam, lag, "on" if config.stitch_enabled else "off", mount.preset))
        cv2.imwrite(os.path.join(out, "overlay_%06d.jpg" % k), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        n_img += 1
        if video:
            if writer is None:
                h, w = img.shape[:2]
                fps = float(camera.get("record_fps") or 10.0) / every
                writer = cv2.VideoWriter(os.path.join(out, "review.mp4"),
                                         cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
            writer.write(img)
    if writer is not None:
        writer.release()

    fields = ["cam_t", "radar_t", "id", "radar_ids", "range_m", "azimuth_deg", "lateral_m",
              "forward_m", "ground_speed_mps", "moving", "coasting", "camera_file"]
    with open(os.path.join(out, "objects.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    # Summary per object
    by_id = {}
    for r in rows:
        by_id.setdefault(r["id"], []).append(r)
    log("%s: %d radar frames, %d camera frames, %d overlays -> %s" % (
        os.path.basename(path), len(frames), len([c for c in cam_index if c[1]]), n_img, out))
    log("stitching %s: %d re-links of a new radar ID, %d merged duplicates" % (
        "on" if config.stitch_enabled else "off", scene.stitcher.rebirths, scene.stitcher.merged))
    log("%-6s %6s %10s %10s %9s  %s" % ("ID", "rows", "range m", "angle deg", "coast %", "radar IDs"))
    for oid, rs in sorted(by_id.items(), key=lambda kv: -len(kv[1])):
        rng = [float(r["range_m"]) for r in rs]
        az = [float(r["azimuth_deg"]) for r in rs]
        coast = 100.0 * sum(int(r["coasting"]) for r in rs) / len(rs)
        ids = sorted({i for r in rs for i in r["radar_ids"].split()}, key=lambda x: (len(x), x))
        log("%-6s %6d %4.2f-%-5.2f %+5.1f..%+5.1f %8.0f  %s" % (
            oid, len(rs), min(rng), max(rng), min(az), max(az), coast, ",".join(ids)))
    return out, rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session")
    ap.add_argument("--out", help="output folder (default: SESSION_review)")
    ap.add_argument("--truth", default="", help='tape references, e.g. "bottle:1.5,wall:3.7"')
    ap.add_argument("--bev-range", type=float, default=10.0)
    ap.add_argument("--every", type=int, default=1, help="draw every Nth camera frame")
    ap.add_argument("--video", action="store_true", help="also write review.mp4")
    ap.add_argument("--no-stitch", action="store_true", help="show the radar's raw tracks")
    for name, help_text in (("forward", "camera ahead of radar, m"), ("lateral", "camera right, m"),
                            ("height", "camera above radar, m"), ("yaw", "camera turned right, deg"),
                            ("pitch", "camera tilted down, deg"), ("hfov", "camera field of view, deg"),
                            ("target-height", "assumed target height, m")):
        ap.add_argument("--" + name, type=float, default=None, help="override recorded mount: " + help_text)
    a = ap.parse_args(argv)
    overrides = {"forward_m": a.forward, "lateral_m": a.lateral, "height_m": a.height,
                 "yaw_deg": a.yaw, "pitch_deg": a.pitch, "hfov_deg": a.hfov,
                 "target_height_m": a.target_height}
    review(a.session, a.out, a.truth, a.bev_range, max(1, a.every), a.video,
           stitch=False if a.no_stitch else None, mount_overrides=overrides)


if __name__ == "__main__":
    main()
