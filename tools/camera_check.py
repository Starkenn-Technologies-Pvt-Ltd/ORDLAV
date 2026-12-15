# -*- coding: utf-8 -*-
"""
Pair phone-camera snapshots with what the radar reports at the same moment,
so reported distance can be checked against tape marks on the floor.

Runs beside the processor (and the visualizer, if open): it tails the newest
objects_*.csv the processor writes, and every --interval seconds fetches one
JPEG from the camera, draws the radar's nearest boresight detections on it and
saves it, plus one row per snapshot in pairs.csv.

The camera is a USB webcam by index (--camera 0, needs opencv-python-headless)
or any phone app that serves a still JPEG over Wi-Fi, e.g. Android
"IP Webcam" (http://<phone-ip>:8080/shot.jpg).

usage:
    python tools/camera_check.py --camera http://192.168.1.23:8080/shot.jpg \\
        --log-dir ../captures/6_camera --out ../captures/6_camera/pairs
"""

import argparse
import csv
import glob
import os
import sys
import time
import urllib.request

if sys.platform != "win32":     # offscreen has no fonts on Windows; no window is shown anyway
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5.QtCore import Qt  # noqa: E402
from PyQt5.QtGui import QColor, QFont, QGuiApplication, QImage, QPainter  # noqa: E402

SOURCES = ("point", "track", "dynamic", "static")
BORESIGHT_HALF_WIDTH_M = 1.5   # lateral window counted as "in front"
MAX_RANGE_M = 30.0
FRAME_GAP_S = 0.5               # rows this close in time belong to one frame


class ObjectsTail:
    """Follows the newest objects_*.csv and keeps the latest complete frame."""

    def __init__(self, log_dir):
        self.log_dir = log_dir
        self.path = None
        self.handle = None
        self.header = None
        self.pending = []       # rows of the frame being written
        self.latest = []        # rows of the last complete frame
        self.latest_time = None

    def _open_newest(self):
        files = glob.glob(os.path.join(self.log_dir, "objects_*.csv"))
        if not files:
            return
        newest = max(files, key=os.path.getmtime)
        if newest == self.path:
            return
        if self.handle:
            self.handle.close()
        self.path = newest
        self.handle = open(newest, newline="", encoding="utf-8")
        self.header = next(csv.reader([self.handle.readline()]))
        self.handle.seek(0, os.SEEK_END)    # only what is logged from now on
        print(f"following {newest}")

    def poll(self):
        self._open_newest()
        if not self.handle:
            return
        for line in self.handle.readlines():
            if not line.endswith("\n"):
                self.handle.seek(self.handle.tell() - len(line))
                break
            row = dict(zip(self.header, next(csv.reader([line]))))
            if self.pending and row["frame_num"] != self.pending[0]["frame_num"]:
                self.latest, self.pending = self.pending, []
                self.latest_time = float(self.latest[0]["timestamp"])
            self.pending.append(row)

    def nearest_ahead(self):
        """Closest detection in front of the radar, per source: (long, lat)."""
        best = {}
        for row in self.latest:
            try:
                x, y = float(row["distX"]), float(row["distY"])
            except (TypeError, ValueError):
                continue
            if abs(y) > BORESIGHT_HALF_WIDTH_M or not 0 < x < MAX_RANGE_M:
                continue
            src = row["source"]
            if src not in best or x < best[src][0]:
                best[src] = (x, y)
        return best


class Camera:
    """A JPEG snapshot URL, or a USB webcam given by its index."""

    def __init__(self, spec):
        self.url, self.capture = None, None
        if spec.isdigit():
            import cv2
            self.cv2 = cv2
            self.capture = cv2.VideoCapture(int(spec), cv2.CAP_DSHOW)
            self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            if not self.capture.isOpened():
                raise RuntimeError(f"webcam {spec} did not open")
        else:
            self.url = spec

    def jpeg(self, timeout=3.0):
        if self.url:
            with urllib.request.urlopen(self.url, timeout=timeout) as response:
                return response.read()
        for _ in range(5):                  # drop frames buffered while idle
            self.capture.grab()
        ok, frame = self.capture.read()
        if not ok:
            raise RuntimeError("webcam returned no frame")
        return self.cv2.imencode(".jpg", frame)[1].tobytes()


def annotate(jpeg, lines, path):
    image = QImage.fromData(jpeg)
    if image.isNull():
        raise ValueError("camera did not return an image")
    image = image.convertToFormat(QImage.Format_RGB32)
    painter = QPainter(image)
    size = max(14, image.height() // 28)
    painter.setFont(QFont("Consolas", size, QFont.Bold))
    pad = size // 2
    box_h = (len(lines) + 1) * int(size * 1.5)
    painter.fillRect(0, 0, image.width(), box_h, QColor(0, 0, 0, 170))
    painter.setPen(QColor(255, 235, 80))
    for i, text in enumerate(lines):
        painter.drawText(pad, int((i + 1) * size * 1.5), text)
    painter.end()
    image.save(path, "JPG", 90)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--camera", required=True, help="Webcam index (e.g. 0) or URL of one JPEG snapshot")
    parser.add_argument("--log-dir", required=True,
                        help="Folder the processor writes objects_*.csv into")
    parser.add_argument("--out", required=True, help="Folder for annotated images")
    parser.add_argument("--interval", type=float, default=2.0)
    args = parser.parse_args()

    app = QGuiApplication(sys.argv[:1])  # noqa: F841 - must outlive the painting
    os.makedirs(args.out, exist_ok=True)
    tail = ObjectsTail(args.log_dir)
    pairs_path = os.path.join(args.out, "pairs.csv")
    new_file = not os.path.exists(pairs_path)
    pairs = open(pairs_path, "a", newline="", encoding="utf-8")
    writer = csv.writer(pairs)
    if new_file:
        writer.writerow(["image", "camera_time", "radar_frame_time"]
                        + [f"{s}_{a}" for s in SOURCES for a in ("long", "lat")])

    camera = Camera(args.camera)
    print(f"camera {args.camera}, every {args.interval:.1f} s; Ctrl+C to stop")
    shot = 0
    try:
        while True:
            started = time.time()
            tail.poll()
            try:
                jpeg = camera.jpeg()
            except Exception as e:
                print(f"camera: {e}")
                time.sleep(args.interval)
                continue
            camera_time = time.time()
            tail.poll()
            best = tail.nearest_ahead()
            age = (camera_time - tail.latest_time) if tail.latest_time else None

            lines = [time.strftime("%H:%M:%S", time.localtime(camera_time))
                     + ("   radar: no frames yet" if age is None
                        else f"   radar frame age {age:.2f} s")]
            for src in SOURCES:
                if src in best:
                    x, y = best[src]
                    lines.append(f"{src:8s} {x:6.2f} m ahead  {y:+5.2f} m lat")
                else:
                    lines.append(f"{src:8s}   none within {BORESIGHT_HALF_WIDTH_M} m of centre")

            shot += 1
            name = f"shot_{shot:04d}_{time.strftime('%H%M%S', time.localtime(camera_time))}.jpg"
            annotate(jpeg, lines, os.path.join(args.out, name))
            cells = []
            for src in SOURCES:
                cells += [f"{best[src][0]:.3f}", f"{best[src][1]:.3f}"] if src in best else ["", ""]
            writer.writerow([name, f"{camera_time:.3f}",
                             f"{tail.latest_time:.3f}" if tail.latest_time else ""] + cells)
            pairs.flush()
            print(" | ".join(lines))
            time.sleep(max(0.0, args.interval - (time.time() - started)))
    except KeyboardInterrupt:
        pass
    finally:
        pairs.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
