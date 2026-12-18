# -*- coding: utf-8 -*-
"""
Camera set-up dialog and live camera window for the visualizer.

The dialog finds USB cameras, shows a preview and makes the operator say
where the camera sits relative to the radar (above it, beside it, in the cabin
with the radar on the bonnet, ...) and enter the measured offsets. The window
shows the camera with the radar scene drawn on it; during a recording the
frames are saved beside the session so tools/session_review.py can line them
up with the radar afterwards.
"""

import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (QCheckBox, QComboBox, QDialog, QDialogButtonBox,
                             QDoubleSpinBox, QFormLayout, QGroupBox, QHBoxLayout,
                             QLabel, QPushButton, QVBoxLayout, QWidget)

import camera_capture as cc

try:
    import camera_overlay
except ImportError:          # OpenCV missing
    camera_overlay = None


def to_pixmap(bgr, max_w=None, max_h=None):
    rgb = np.ascontiguousarray(bgr[:, :, ::-1])
    h, w = rgb.shape[:2]
    image = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888).copy()
    pix = QPixmap.fromImage(image)
    if max_w and max_h:
        pix = pix.scaled(max_w, max_h, Qt.KeepAspectRatio, Qt.SmoothTransformation)
    return pix


class CameraDialog(QDialog):
    """Pick the camera and where it is mounted. ``result_config()`` returns
    {'enabled', 'index', 'mount'} for QSettings."""

    PLACEHOLDER = "__choose__"

    def __init__(self, config, parent=None, cameras=None):
        super().__init__(parent)
        self.setWindowTitle("Camera")
        self.setMinimumWidth(720)
        self.config = dict(config or {})
        self.mount = cc.CameraMount.from_dict(self.config.get("mount"))
        root = QVBoxLayout(self)

        if cc.cv2 is None:
            root.addWidget(QLabel("OpenCV is not available in this build: no camera support."))

        top = QGroupBox("1. Camera")
        form = QFormLayout(top)
        row = QHBoxLayout()
        self.camera_combo = QComboBox()
        self.find_button = QPushButton("Find cameras")
        self.find_button.clicked.connect(self.find_cameras)
        self.preview_button = QPushButton("Preview")
        self.preview_button.clicked.connect(self.preview)
        row.addWidget(self.camera_combo, 1)
        row.addWidget(self.find_button)
        row.addWidget(self.preview_button)
        form.addRow("USB camera", row)
        note = QLabel("Camera 0 is usually the laptop's built-in camera; a USB camera is "
                      "normally 1 or higher. Use Preview to check which is which.")
        note.setWordWrap(True)
        note.setObjectName("caption")
        form.addRow(note)
        self.preview_label = QLabel("No preview")
        self.preview_label.setAlignment(Qt.AlignCenter)
        self.preview_label.setMinimumHeight(260)
        form.addRow(self.preview_label)
        root.addWidget(top)

        pos = QGroupBox("2. Where is the camera, relative to the radar?")
        form = QFormLayout(pos)
        self.preset_combo = QComboBox()
        self.preset_combo.addItem("-- choose the camera position --", self.PLACEHOLDER)
        for key, (label, _, _) in cc.PRESETS.items():
            self.preset_combo.addItem(label, key)
        form.addRow("Position", self.preset_combo)
        self.preset_help = QLabel("")
        self.preset_help.setWordWrap(True)
        self.preset_help.setObjectName("caption")
        form.addRow(self.preset_help)

        def spin(value, lo, hi, suffix, step=0.05, decimals=2):
            box = QDoubleSpinBox()
            box.setRange(lo, hi)
            box.setDecimals(decimals)
            box.setSingleStep(step)
            box.setSuffix(suffix)
            box.setValue(value)
            box.valueChanged.connect(self._values_changed)
            return box
        m = self.mount
        self.forward = spin(m.forward_m, -10, 10, " m")
        self.lateral = spin(m.lateral_m, -5, 5, " m")
        self.height = spin(m.height_m, -5, 5, " m")
        self.yaw = spin(m.yaw_deg, -90, 90, " deg", 0.5, 1)
        self.pitch = spin(m.pitch_deg, -45, 45, " deg", 0.5, 1)
        self.hfov = spin(m.hfov_deg, 20, 170, " deg", 1, 0)
        self.target_h = spin(m.target_height_m, -3, 3, " m")
        form.addRow("Camera ahead of radar (+) / behind (-)", self.forward)
        form.addRow("Camera right of radar (+) / left (-)", self.lateral)
        form.addRow("Camera above radar (+) / below (-)", self.height)
        form.addRow("Camera turned right of radar boresight", self.yaw)
        form.addRow("Camera tilted down", self.pitch)
        form.addRow("Camera horizontal field of view", self.hfov)
        form.addRow("Assumed target height above radar", self.target_h)
        note = QLabel("Measure with a tape from the radar face. The radar has no elevation, "
                      "so detections are drawn at the target height. Check the preview: the "
                      "0 deg line should run through a target placed straight ahead of the radar.")
        note.setWordWrap(True)
        note.setObjectName("caption")
        form.addRow(note)
        root.addWidget(pos)

        self.enabled = QCheckBox("Use this camera: live camera window, and record it with RECORD")
        self.enabled.setChecked(bool(self.config.get("enabled", True)))
        root.addWidget(self.enabled)

        self.buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        self.buttons.accepted.connect(self.accept)
        self.buttons.rejected.connect(self.reject)
        root.addWidget(self.buttons)

        self._frame = None
        if cameras is not None:
            self._fill_cameras(cameras)
        else:
            self._fill_cameras([{"index": self.config["index"], "width": 0, "height": 0}]
                               if "index" in self.config else [])
        saved = self.config.get("mount", {}).get("preset") if self.config.get("mount") else None
        i = self.preset_combo.findData(saved) if saved else 0
        self.preset_combo.setCurrentIndex(max(i, 0))
        self.preset_combo.currentIndexChanged.connect(self._preset_changed)
        self._update_help()
        self._update_ok()

    # ── cameras ──
    def _fill_cameras(self, cameras):
        self.camera_combo.clear()
        for cam in cameras:
            size = " (%dx%d)" % (cam["width"], cam["height"]) if cam["width"] else ""
            hint = "  built-in?" if cam["index"] == 0 else "  USB?"
            self.camera_combo.addItem("Camera %d%s%s" % (cam["index"], size, hint), cam["index"])
        if "index" in self.config:
            i = self.camera_combo.findData(self.config["index"])
            if i >= 0:
                self.camera_combo.setCurrentIndex(i)
        elif self.camera_combo.count() > 1:
            self.camera_combo.setCurrentIndex(1)      # prefer the USB camera
        self._update_ok()

    def find_cameras(self):
        self.find_button.setText("Searching...")
        self.find_button.repaint()
        cams = cc.list_cameras()
        self.find_button.setText("Find cameras")
        self._fill_cameras(cams)
        if not cams:
            self.preview_label.setText("No camera found. Plug in the USB camera and press "
                                       "Find cameras again.")

    def preview(self):
        if self.camera_combo.currentData() is None:
            return
        self._frame = cc.snapshot(self.camera_combo.currentData())
        self._show_preview()

    def _show_preview(self):
        if self._frame is None:
            self.preview_label.setText("Camera gave no image")
            return
        img = self._frame.copy()
        if camera_overlay is not None:
            camera_overlay.draw_guides(img, self.current_mount())
        self.preview_label.setPixmap(to_pixmap(img, 640, 300))

    # ── position ──
    def _preset_changed(self):
        key = self.preset_combo.currentData()
        if key and key != self.PLACEHOLDER and key != "custom":
            values = cc.PRESETS[key][2]
            for box, name in ((self.forward, "forward_m"), (self.lateral, "lateral_m"),
                              (self.height, "height_m"), (self.yaw, "yaw_deg"),
                              (self.pitch, "pitch_deg")):
                box.blockSignals(True)
                box.setValue(values[name])
                box.blockSignals(False)
        self._update_help()
        self._update_ok()
        if self._frame is not None:
            self._show_preview()

    def _values_changed(self):
        if self._frame is not None:
            self._show_preview()

    def _update_help(self):
        key = self.preset_combo.currentData()
        self.preset_help.setText(cc.PRESETS[key][1] if key in cc.PRESETS
                                 else "Choose the position before using the camera.")

    def _update_ok(self):
        ok = (self.preset_combo.currentData() != self.PLACEHOLDER
              and self.camera_combo.currentData() is not None)
        self.buttons.button(QDialogButtonBox.Ok).setEnabled(ok)

    def current_mount(self):
        key = self.preset_combo.currentData()
        return cc.CameraMount(
            preset=key if key != self.PLACEHOLDER else "custom",
            forward_m=self.forward.value(), lateral_m=self.lateral.value(),
            height_m=self.height.value(), yaw_deg=self.yaw.value(),
            pitch_deg=self.pitch.value(), hfov_deg=self.hfov.value(),
            target_height_m=self.target_h.value())

    def result_config(self):
        return {"enabled": self.enabled.isChecked(),
                "index": self.camera_combo.currentData(),
                "mount": self.current_mount().as_dict(),
                "asked": True}


class CameraWindow(QWidget):
    """Camera image with the current radar scene drawn on it.

    ``source()`` returns (bgr image or None, status text); the window redraws
    ten times a second."""

    def __init__(self, scene_getter, mount_getter, source, parent=None):
        super().__init__(parent, Qt.Window)
        self.setWindowTitle("Camera - radar overlay")
        self.resize(960, 600)
        self.scene_getter = scene_getter
        self.mount_getter = mount_getter
        self.source = source
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.image = QLabel("Waiting for camera...")
        self.image.setAlignment(Qt.AlignCenter)
        self.image.setMinimumSize(320, 200)
        layout.addWidget(self.image, 1)
        self.status = QLabel("")
        self.status.setObjectName("caption")
        layout.addWidget(self.status)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)

    def refresh(self):
        frame, text = self.source()
        self.status.setText(text)
        if frame is None:
            return
        scene = self.scene_getter()
        mount = self.mount_getter()
        if camera_overlay is not None and scene is not None and mount is not None:
            camera_overlay.draw_all(frame, scene, mount)
        self.image.setPixmap(to_pixmap(frame, self.image.width(), self.image.height()))

    def closeEvent(self, event):
        self.timer.stop()
        event.accept()
