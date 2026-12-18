# -*- coding: utf-8 -*-
"""
Orion Radar Visualizer — live bird's-eye view of the radar frame stream.

Connects to CAN_Frame_Processor_v1.4.py on localhost:5001 and renders each
frame: detected point cloud, clusters, tracked objects, the static and moving
objects of interest, alarm threshold bands and ego speed.

The scene is painted in one pass with QPainter rather than by moving child
widgets around, which keeps the frame cost flat and allows real geometry —
velocity vectors, cluster extents, threshold bands.
"""

import argparse
import datetime
import json
import math
import socket
import sys
import time
from collections import deque

from PyQt5.QtCore import (QPointF, QRectF, QSettings, Qt, QThread, QTimer,
                          pyqtSignal)
from PyQt5.QtGui import (QBrush, QColor, QFont, QFontMetrics, QPainter,
                         QPainterPath, QPen, QPixmap, QPolygonF)
from PyQt5.QtWidgets import (QApplication, QButtonGroup, QCheckBox, QColorDialog, QComboBox, QDialog,
                             QDialogButtonBox, QDoubleSpinBox, QFormLayout,
                             QFrame, QGroupBox, QHBoxLayout, QHeaderView,
                             QLabel, QMainWindow, QPushButton, QScrollArea,
                             QSizePolicy, QSpinBox, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget, QMessageBox)

from ccvs_sender import MAX_SPEED_KMH, CcvsSender
from scene_model import (MAX_TRACKED_OBJ, SceneConfig, SceneModel, active_mode,
                         classify_track)
from session_recorder import SessionRecorder, read_session, session_camera_folder

# Camera support needs OpenCV; without it the visualizer still runs.
try:
    import camera_capture
    from camera_panel import CameraDialog, CameraWindow
except ImportError:
    camera_capture = None

# Zones whose colour the operator can change, with their labels
ZONE_ROLES = [('alarm_1', "FCWS L1 band"), ('alarm_2', "FCWS L2 band"),
              ('alarm_3', "FCWS L3 band"), ('fcws_zone', "FCWS corridor"),
              ('mois_zone', "MOIS zone")]

HOST = '127.0.0.1'   # CAN Processor IP
PORT = 5001          # CAN Processor Port

# ── Themes ─────────────────────────────────────────────────────────────────
# Each theme is a flat map of role -> hex colour. Roles are referenced by name
# everywhere, so adding a theme needs no changes to the drawing code.
THEMES = {
    'dark': {
        'bg_deep': '#080B10', 'bg_plot': '#0B0F16',
        'grid_minor': '#161C26', 'grid_major': '#222C3A', 'axis_line': '#35435A',
        'text_dim': '#6A7A92', 'text_mid': '#9AAAC2', 'text_bright': '#E6EDF7',
        'header_bg': '#0C1119', 'panel_bg': '#0E131B', 'panel_border': '#1E2735',
        'label_bg': '#080B10',
        'point_near': '#FF8A3D', 'point_still': '#36D6E7', 'point_away': '#4D7CFF',
        'cluster': '#FFC53D', 'track': '#5AA9FF',
        'static_ooi': '#FF4D6D', 'dynamic_ooi': '#FF2D55', 'ego': '#2BD97C',
        'alarm_1': '#2BD97C', 'alarm_2': '#FFB020', 'alarm_3': '#FF3B30',
        'marker_edge': '#FFFFFF',
        'coverage': '#2EC4A6', 'fov': '#8A9BB5', 'track_static': '#7D8BA3',
        'fcws_zone': '#B48CFF', 'mois_zone': '#FF9F1C',
    },
    'light': {
        'bg_deep': '#EDF0F5', 'bg_plot': '#FFFFFF',
        'grid_minor': '#E4E9F1', 'grid_major': '#CCD5E2', 'axis_line': '#93A1B8',
        'text_dim': '#78849A', 'text_mid': '#4B5870', 'text_bright': '#121923',
        'header_bg': '#FFFFFF', 'panel_bg': '#FFFFFF', 'panel_border': '#D5DCE8',
        'label_bg': '#FFFFFF',
        'point_near': '#D9480F', 'point_still': '#0B7F93', 'point_away': '#2A52CC',
        'cluster': '#B8860B', 'track': '#1760C4',
        'static_ooi': '#C81E43', 'dynamic_ooi': '#D00A3C', 'ego': '#0E8A4C',
        'alarm_1': '#15803D', 'alarm_2': '#C2740A', 'alarm_3': '#DC2626',
        'marker_edge': '#1B2430',
        'coverage': '#0E8F78', 'fov': '#5B6B85', 'track_static': '#6B778C',
        'fcws_zone': '#7C4DDB', 'mois_zone': '#D97706',
    },
}

DEFAULT_THEME = 'dark'

# Opacity of the plate drawn behind on-plot text, per theme
LABEL_BG_ALPHA = {'dark': 205, 'light': 225}


def theme_colour(theme_name, role, alpha=None):
    """QColor for a role in a theme, optionally with an alpha override."""
    colour = QColor(THEMES[theme_name][role])
    if alpha is not None:
        colour.setAlpha(alpha)
    return colour


def rgba(theme_name, role, alpha):
    """CSS rgba() string for the Qt style sheet; alpha is 0-1."""
    colour = QColor(THEMES[theme_name][role])
    return f"rgba({colour.red()},{colour.green()},{colour.blue()},{alpha})"


ALARM_ROLES = ['alarm_1', 'alarm_2', 'alarm_3']
ALARM_LABELS = ['L1', 'L2', 'L3']

# Field of view drawn as the "nominal" fan. These are assumptions, not values
# read from the radar: confirm them against the antenna and chirp design. The
# coverage map beside it shows what the radar actually detected.
NOMINAL_FOV_DEG = 60.0       # each side of boresight
NOMINAL_RANGE_M = 120.0      # mrr_config_chirp_design_MRR120.h


def class_role(item):
    """Theme role for a classified point: closing / static / opening."""
    if not item['moving']:
        return 'point_still'
    return 'point_near' if item['residual'] < 0 else 'point_away'


def nice_ceiling(value, steps=(1, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10)):
    """Smallest 'round' number >= value, for axis limits."""
    if value <= 0:
        return 1.0
    magnitude = 10 ** math.floor(math.log10(value))
    for step in steps:
        if step * magnitude >= value:
            return step * magnitude
    return 10 * magnitude


class SocketClientThread(QThread):
    """Background reader for the processor's newline-delimited JSON stream."""

    data_received = pyqtSignal(object)
    connection_changed = pyqtSignal(bool)

    def __init__(self):
        super().__init__()
        self.running = True
        self.buffer = ""

    def run(self):
        while self.running:
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as client_socket:
                    client_socket.settimeout(5.0)
                    client_socket.connect((HOST, PORT))
                    self.connection_changed.emit(True)
                    self.buffer = ""

                    while self.running:
                        try:
                            chunk = client_socket.recv(65536).decode('utf-8', 'replace')
                        except socket.timeout:
                            continue
                        if not chunk:
                            break  # connection closed

                        self.buffer += chunk
                        while "\n" in self.buffer:
                            message, self.buffer = self.buffer.split("\n", 1)
                            self._handle_message(message.strip())

                self.connection_changed.emit(False)
            except (ConnectionRefusedError, socket.timeout, OSError):
                self.connection_changed.emit(False)
                self.sleep(2)
            except Exception as e:
                print(f"Socket error: {e}")
                self.connection_changed.emit(False)
                self.sleep(2)

    def _handle_message(self, message):
        if not message or not message.startswith(('{', '[')):
            return
        try:
            payload = json.loads(message)
        except json.JSONDecodeError:
            return  # a partial frame from a dropped connection
        if isinstance(payload, dict) and '_keepalive' in payload:
            return
        self.data_received.emit(payload)

    def stop(self):
        self.running = False
        self.quit()
        self.wait(2000)


class RadarPlotWidget(QWidget):
    """Bird's-eye radar scene, painted in a single pass per frame."""

    MARGIN_LEFT = 54
    MARGIN_RIGHT = 16
    MARGIN_TOP = 34
    MARGIN_BOTTOM = 34

    def __init__(self, theme=DEFAULT_THEME, parent=None):
        super(RadarPlotWidget, self).__init__(parent)
        self.setMinimumSize(640, 480)
        self.setAutoFillBackground(True)
        self.theme = theme

        # Scene extent in metres. Only the range is set: the lateral extent
        # follows from the widget's aspect ratio so that both axes share one
        # metres-per-pixel scale. Without that, a rotated footprint shears and
        # headings read as the wrong angle.
        # The bench unit's detections stop near 60 m; scroll to zoom out.
        self.max_range = 80.0
        self.grid_step = 10.0

        self.frame = {}
        self.detected_points = []
        self.tracks = []
        self.clusters = []
        self.static_obj = None
        self.dynamic_obj = None
        self.alarm_thresholds = None
        self.alarm_type = None
        self.ego_speed_mps = None
        self.object_counts = {}
        # Classified points/tracks and coverage, owned by the main window
        self.scene = None
        # Operator-chosen zone colours, role -> '#RRGGBB'; empty = theme
        self.zone_colours = {}

        self._grid_cache = None
        self._grid_key = None

    def c(self, role, alpha=None):
        """Colour for a role in the active theme."""
        return theme_colour(self.theme, role, alpha)

    def zc(self, role, alpha=None):
        """Zone colour: the operator's choice if set, else the theme's."""
        override = self.zone_colours.get(role)
        colour = QColor(override) if override else self.c(role)
        if alpha is not None:
            colour.setAlpha(alpha)
        return colour

    def set_theme(self, theme):
        self.theme = theme
        self._grid_cache = None
        self.update()


    # ── Data in ────────────────────────────────────────────────────────────

    def update_data(self, json_data):
        """Store the latest frame and request a repaint."""
        try:
            self.frame = json_data or {}

            self.detected_points = self._section(['Point_cloud', 'Detect_Points'])
            self.tracks = self._section(['Tracked_obj', 'Track_Objects'])
            self.clusters = self._section(['Cluster_obj', 'Clusters'])

            self.static_obj = self._object_of_interest('Static_obj')
            self.dynamic_obj = self._object_of_interest('Dynamic_obj')

            thresholds = self.frame.get('Alarm_thresh') or {}
            if thresholds:
                self.alarm_thresholds = thresholds
            status = self.frame.get('Alarm_status') or {}
            self.alarm_type = status.get('Alarm_type')
            self.object_counts = self.frame.get('Object_counts') or {}

            try:
                # DBC Vehicle_Data_Speed is m/s, not km/h
                self.ego_speed_mps = float(
                    (self.frame.get('ego_speed') or {}).get('ego_speed'))
            except (TypeError, ValueError):
                pass  # keep the last known ego speed

            self.update()
        except Exception as e:
            print(f"Error updating radar plot: {e}")

    def _section(self, path):
        node = self.frame
        for key in path:
            if not isinstance(node, dict):
                return []
            node = node.get(key)
        return node if isinstance(node, list) else []

    def _object_of_interest(self, key):
        """CAN 'x' is longitudinal range and 'y' is lateral offset."""
        payload = self.frame.get(key) or {}
        if 'x_val' not in payload or 'y_val' not in payload:
            return None
        try:
            return {
                'range': float(payload['x_val']),
                'lateral': float(payload['y_val']),
                'vx': float(payload.get('Vx_val', 0.0) or 0.0),
                'vy': float(payload.get('Vy_val', 0.0) or 0.0),
            }
        except (TypeError, ValueError):
            return None

    # ── Coordinate mapping ─────────────────────────────────────────────────

    def plot_rect(self):
        return QRectF(
            self.MARGIN_LEFT, self.MARGIN_TOP,
            max(1, self.width() - self.MARGIN_LEFT - self.MARGIN_RIGHT),
            max(1, self.height() - self.MARGIN_TOP - self.MARGIN_BOTTOM),
        )

    def scale(self):
        """Pixels per metre, identical on both axes."""
        return self.plot_rect().height() / self.max_range

    @property
    def half_width(self):
        """Lateral extent visible each side of boresight, in metres."""
        return (self.plot_rect().width() / 2.0) / self.scale()

    def to_pixel_x(self, lateral_m):
        rect = self.plot_rect()
        return rect.center().x() + lateral_m * self.scale()

    def to_pixel_y(self, range_m):
        return self.plot_rect().bottom() - range_m * self.scale()

    def metres_to_pixels_x(self, metres):
        return metres * self.scale()

    def metres_to_pixels_y(self, metres):
        return metres * self.scale()

    # ── Background ─────────────────────────────────────────────────────────

    def _build_grid(self):
        """Grid and axes, cached until the geometry or scale changes."""
        pixmap = QPixmap(self.size())
        pixmap.fill(self.c('bg_deep'))
        rect = self.plot_rect()

        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.Antialiasing, False)
        painter.fillRect(rect, self.c('bg_plot'))

        label_font = QFont("Helvetica Neue", 9)
        painter.setFont(label_font)

        # Lateral grid, stepping outward from boresight to the visible edge
        step = self.grid_step
        limit = self.half_width
        ticks = [0.0]
        value = step
        while value <= limit + 1e-6:
            ticks.extend((-value, value))
            value += step

        for lateral in sorted(ticks):
            x = self.to_pixel_x(lateral)
            is_major = abs(lateral) < 1e-6
            painter.setPen(QPen(self.c('axis_line') if is_major else self.c('grid_minor'),
                                2 if is_major else 1))
            painter.drawLine(int(x), int(rect.top()), int(x), int(rect.bottom()))
            painter.setPen(QPen(self.c('text_mid') if is_major else self.c('text_dim')))
            painter.drawText(QRectF(x - 24, rect.bottom() + 6, 48, 16),
                             Qt.AlignCenter, f"{lateral:g}")

        # Range grid, with the top of the scene always labelled
        range_m = 0.0
        range_ticks = []
        while range_m <= self.max_range + 1e-6:
            range_ticks.append(range_m)
            range_m += self.grid_step
        if range_ticks and abs(range_ticks[-1] - self.max_range) > self.grid_step * 0.3:
            range_ticks.append(self.max_range)

        for range_m in range_ticks:
            y = self.to_pixel_y(range_m)
            is_major = abs(range_m % (self.grid_step * 5)) < 1e-6
            painter.setPen(QPen(self.c('grid_major') if is_major else self.c('grid_minor'), 1))
            painter.drawLine(int(rect.left()), int(y), int(rect.right()), int(y))
            if range_m > 0:
                painter.setPen(QPen(self.c('text_mid') if is_major else self.c('text_dim')))
                painter.drawText(QRectF(2, y - 9, self.MARGIN_LEFT - 8, 18),
                                 Qt.AlignRight | Qt.AlignVCenter, f"{range_m:g}")

        # Plot border
        painter.setPen(QPen(self.c('panel_border'), 1))
        painter.drawRect(rect)

        # Axis captions
        painter.setPen(QPen(self.c('text_mid')))
        painter.setFont(QFont("Helvetica Neue", 9, QFont.DemiBold))
        painter.drawText(QRectF(2, 4, 110, 14),
                         Qt.AlignLeft | Qt.AlignVCenter, "RANGE (m)")
        painter.drawText(QRectF(rect.right() - 130, rect.bottom() + 16, 130, 16),
                         Qt.AlignRight | Qt.AlignVCenter, "LATERAL (m)")
        painter.end()
        return pixmap

    # ── Painting ───────────────────────────────────────────────────────────

    def paintEvent(self, event):
        key = (self.width(), self.height(), self.max_range,
               self.grid_step, self.theme)
        if self._grid_cache is None or self._grid_key != key:
            self._grid_cache = self._build_grid()
            self._grid_key = key

        painter = QPainter(self)
        painter.drawPixmap(0, 0, self._grid_cache)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.setClipRect(self.plot_rect())

        config = self.scene.config if self.scene is not None else None
        fcws_on = config is None or config.fcws_enabled

        self._draw_coverage(painter)
        self._draw_fov(painter)
        if config is not None and config.fcws_enabled:
            self._draw_zone(painter, -config.fcws_half_width_m, config.fcws_half_width_m,
                            config.fcws_min_range_m, config.fcws_max_range_m,
                            self.zc('fcws_zone'), "FCWS")
        if config is not None and config.mois_enabled:
            self._draw_zone(painter, -config.mois_half_width_m, config.mois_half_width_m,
                            0.0, config.mois_length_m, self.zc('mois_zone'), "MOIS")
        if config is not None and active_mode(config) == 'normal':
            self._draw_zone(painter, -config.normal_half_width_m, config.normal_half_width_m,
                            0.0, config.normal_max_range_m, self.c('text_mid'), "LIMIT")
        if fcws_on:
            self._draw_alarm_bands(painter)
        self._draw_boresight(painter)
        self._draw_clusters(painter)
        self._draw_points(painter)
        if self.scene is not None:
            self._draw_outside_objects(painter)
            self._draw_scene_objects(painter)
        else:
            self._draw_tracks(painter)
        # 0x510 / 0x590 are the FCWS function's own output
        if fcws_on:
            self._draw_objects_of_interest(painter)

        painter.setClipping(False)
        self._draw_ego(painter)
        self._draw_legend(painter)
        painter.end()

    def _draw_zone(self, painter, lat_lo, lat_hi, range_lo, range_hi, colour, label):
        """A rectangular zone in front of the vehicle (FCWS corridor, MOIS area)."""
        top_left = QPointF(self.to_pixel_x(lat_lo), self.to_pixel_y(min(range_hi, self.max_range * 2)))
        bottom_right = QPointF(self.to_pixel_x(lat_hi), self.to_pixel_y(range_lo))
        rect = QRectF(top_left, bottom_right)
        fill = QColor(colour)
        fill.setAlpha(26)
        edge = QColor(colour)
        edge.setAlpha(190)
        painter.setBrush(QBrush(fill))
        painter.setPen(QPen(edge, 1.4, Qt.DashLine))
        painter.drawRect(rect)
        painter.setFont(QFont("Helvetica Neue", 8, QFont.DemiBold))
        painter.setPen(QPen(edge))
        label_y = max(rect.top(), self.plot_rect().top() + 40)
        painter.drawText(QRectF(rect.right() + 4, label_y, 60, 14),
                         Qt.AlignLeft | Qt.AlignVCenter, label)

    def _draw_alarm_bands(self, painter):
        """Shade the moving-object alarm distance bands along the range axis."""
        if not self.alarm_thresholds:
            return
        rect = self.plot_rect()
        levels = []
        for index, key in enumerate(('Level_1_Mov', 'Level_2_Mov', 'Level_3_Mov')):
            try:
                value = float(self.alarm_thresholds.get(key))
            except (TypeError, ValueError):
                continue
            if value > 0:
                levels.append((value, self.zc(ALARM_ROLES[index]), ALARM_LABELS[index]))

        # Paint each band only between its own bounds. Shading every band from
        # the ego outwards would stack three tints into a muddy block.
        levels.sort(reverse=True)
        for index, (distance, colour, label) in enumerate(levels):
            outer = min(distance, self.max_range)
            inner = min(levels[index + 1][0], self.max_range) if index + 1 < len(levels) else 0.0
            y = self.to_pixel_y(outer)
            y_inner = self.to_pixel_y(inner)

            band = QColor(colour)
            band.setAlpha(22)
            painter.fillRect(QRectF(rect.left(), y, rect.width(), y_inner - y), band)

            pen_colour = QColor(colour)
            pen_colour.setAlpha(150)
            pen = QPen(pen_colour, 1, Qt.DashLine)
            painter.setPen(pen)
            painter.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))

            painter.setFont(QFont("Helvetica Neue", 8, QFont.DemiBold))
            painter.setPen(QPen(colour))
            painter.drawText(QRectF(rect.left() + 6, y - 14, 90, 13),
                             Qt.AlignLeft | Qt.AlignVCenter, f"{label}  {distance:g} m")

    def _sector_path(self, r_lo, r_hi, az_lo, az_hi):
        """Annular sector between two ranges and two azimuths (deg, +right).

        Both axes share one metres-per-pixel scale, so circles stay circles.
        Qt measures angles anticlockwise from 3 o'clock; boresight is 12.
        """
        origin = QPointF(self.to_pixel_x(0.0), self.to_pixel_y(0.0))
        scale = self.scale()

        def ring(radius_m):
            r = radius_m * scale
            return QRectF(origin.x() - r, origin.y() - r, 2 * r, 2 * r)

        def at(radius_m, az):
            a = math.radians(az)
            return QPointF(self.to_pixel_x(radius_m * math.sin(a)),
                           self.to_pixel_y(radius_m * math.cos(a)))

        # arcTo joins the current point to the arc's start with a straight
        # line, which draws the radial edges.
        path = QPainterPath(at(r_lo, az_lo))
        path.arcTo(ring(r_hi), 90.0 - az_lo, -(az_hi - az_lo))
        if r_lo > 0:
            path.arcTo(ring(r_lo), 90.0 - az_hi, az_hi - az_lo)
        path.closeSubpath()
        return path

    def _draw_coverage(self, painter):
        """Every cell the radar has detected something in, shaded by how often.

        This is the area the radar actually covers on this mounting - built up
        from its own detections, not taken from a datasheet.
        """
        if self.scene is None or not self.scene.coverage.total:
            return
        coverage = self.scene.coverage
        log_peak = math.log1p(coverage.peak)
        painter.setPen(Qt.NoPen)
        for r_lo, r_hi, az_lo, az_hi, count in coverage.cells():
            if r_lo > self.max_range:
                continue
            colour = QColor(self.c('coverage'))
            colour.setAlpha(int(70 + 150 * math.log1p(count) / log_peak))
            painter.setBrush(QBrush(colour))
            painter.drawPath(self._sector_path(r_lo, r_hi, az_lo, az_hi))

    def _draw_fov(self, painter):
        """Nominal field of view (assumed) and the observed extent (measured)."""
        painter.setBrush(Qt.NoBrush)
        fov = NOMINAL_FOV_DEG
        reach = min(NOMINAL_RANGE_M, self.max_range * 1.5)
        painter.setPen(QPen(self.c('fov', 150), 1.2, Qt.DashLine))
        painter.drawPath(self._sector_path(0.0, reach, -fov, fov))

        extent = self.scene.coverage_extent() if self.scene else None
        furthest = self.scene.furthest_real if self.scene else None
        if extent:
            az_lo, az_hi, r_max = extent
            painter.setPen(QPen(self.c('coverage', 220), 1.6))
            painter.drawPath(self._sector_path(0.0, r_max, az_lo, az_hi))
            tip = math.radians((az_lo + az_hi) / 2.0)
            label_r = min(r_max, self.max_range * 0.92)
            share = 100.0 - 2 * self.scene.config.coverage_trim_pct
            text = f"seen {az_lo:+.0f}° to {az_hi:+.0f}°, {r_max:.0f} m ({share:.0f}%)"
            if furthest:
                text += f"  ·  furthest {furthest[0]:.1f} m"
            self._draw_label(painter, text,
                             self.to_pixel_x(label_r * math.sin(tip)) + 8,
                             self.to_pixel_y(label_r * math.cos(tip)), self.c('coverage'))
        if furthest and self._in_view(furthest[2], furthest[3]):
            # Diamond at the furthest real detection since the last reset
            x, y = self.to_pixel_x(furthest[2]), self.to_pixel_y(furthest[3])
            painter.setPen(QPen(self.c('coverage'), 1.6))
            painter.setBrush(Qt.NoBrush)
            painter.drawPolygon(QPolygonF([QPointF(x, y - 7), QPointF(x + 7, y),
                                           QPointF(x, y + 7), QPointF(x - 7, y)]))

        rect = self.plot_rect()
        self._draw_label(painter, f"nominal ±{fov:.0f}° (assumed)",
                         rect.left() + 8, rect.top() + 28, self.c('fov'))

    def _draw_boresight(self, painter):
        rect = self.plot_rect()
        x = self.to_pixel_x(0.0)
        pen = QPen(self.c('track', 55), 1, Qt.DashLine)
        painter.setPen(pen)
        painter.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))

    def _doppler_colour(self, doppler):
        """Warm for closing targets, cool for opening ones."""
        if doppler is None:
            return self.c('point_still')
        if doppler < -1.0:
            return self.c('point_near')
        if doppler > 1.0:
            return self.c('point_away')
        return self.c('point_still')

    def _draw_points(self, painter):
        painter.setPen(Qt.NoPen)
        if self.scene is not None:
            # Coloured by motion over the ground, with ego speed removed.
            # Ghosts, when shown, are hollow so they never pass for real ones.
            mois_on = self.scene.config.mois_enabled
            for point in self.scene.points:
                if not point.get('visible', True):
                    continue
                if not self._in_view(point['lateral'], point['range']):
                    continue
                centre = QPointF(self.to_pixel_x(point['lateral']),
                                 self.to_pixel_y(point['range']))
                inside = point.get('in_limit', True)
                # Outside the active mode's limit: not a detection, drawn grey
                colour = QColor(self.c(class_role(point) if inside else 'text_dim'))
                if not inside:
                    colour.setAlpha(120)
                    painter.setBrush(QBrush(colour))
                    painter.drawEllipse(centre, 2.6, 2.6)
                    continue
                if point.get('ghost'):
                    colour.setAlpha(150)
                    painter.setBrush(Qt.NoBrush)
                    painter.setPen(QPen(colour, 1.1, Qt.DotLine))
                    painter.drawEllipse(centre, 4.2, 4.2)
                    painter.setPen(Qt.NoPen)
                    continue
                colour.setAlpha(235)
                painter.setBrush(QBrush(colour))
                painter.drawEllipse(centre, 3.4, 3.4)
                if mois_on and point.get('in_mois'):
                    painter.setBrush(Qt.NoBrush)
                    painter.setPen(QPen(self.zc('mois_zone'), 1.6))
                    painter.drawEllipse(centre, 7.0, 7.0)
                    painter.setPen(Qt.NoPen)
            return
        for point in self.detected_points:
            try:
                lateral = float(point.get('D_X', 0.0))
                range_m = float(point.get('D_Y', 0.0))
            except (TypeError, ValueError):
                continue
            if not self._in_view(lateral, range_m):
                continue

            colour = QColor(self._doppler_colour(point.get('Doppler')))
            colour.setAlpha(225)
            painter.setBrush(QBrush(colour))
            centre = QPointF(self.to_pixel_x(lateral), self.to_pixel_y(range_m))
            painter.drawEllipse(centre, 3.0, 3.0)

    def _draw_clusters(self, painter):
        for cluster in self.clusters:
            try:
                lateral = float(cluster.get('C_X', 0.0))
                range_m = float(cluster.get('C_Y', 0.0))
            except (TypeError, ValueError):
                continue
            if not self._in_view(lateral, range_m):
                continue

            half_x = float(cluster.get('C_SX', 0.0) or 0.0)
            half_y = float(cluster.get('C_SY', 0.0) or 0.0)
            width = max(self.metres_to_pixels_x(half_x) * 2.0, 14.0)
            height = max(self.metres_to_pixels_y(half_y) * 2.0, 14.0)
            centre = QPointF(self.to_pixel_x(lateral), self.to_pixel_y(range_m))

            fill = QColor(self.c('cluster'))
            fill.setAlpha(34)
            edge = QColor(self.c('cluster'))
            edge.setAlpha(170)
            painter.setBrush(QBrush(fill))
            painter.setPen(QPen(edge, 1.2))
            painter.drawRoundedRect(
                QRectF(centre.x() - width / 2, centre.y() - height / 2, width, height),
                5, 5)

    def _draw_tracks(self, painter):
        font = QFont("Helvetica Neue", 8, QFont.DemiBold)
        painter.setFont(font)

        for index, track in enumerate(self.tracks):
            try:
                lateral = float(track.get('T_X', 0.0))
                range_m = float(track.get('T_Y', 0.0))
                v_lateral = float(track.get('T_Vx', 0.0) or 0.0)
                v_range = float(track.get('T_Vy', 0.0) or 0.0)
            except (TypeError, ValueError):
                continue
            if not self._in_view(lateral, range_m):
                continue

            centre = QPointF(self.to_pixel_x(lateral), self.to_pixel_y(range_m))

            ego = self.scene.ego_mps if self.scene is not None else 0.0
            ground, moving = classify_track(v_lateral, v_range, ego)
            colour = self.c('track' if moving else 'track_static')

            halo = QColor(colour)
            halo.setAlpha(38)
            painter.setPen(Qt.NoPen)
            painter.setBrush(QBrush(halo))
            painter.drawEllipse(centre, 15, 15)

            heading, _ = self.object_heading(v_range, v_lateral)
            length, width = self.object_footprint(lateral, range_m)
            self._draw_oriented_box(painter, centre, length, width, heading,
                                    colour, fill_alpha=30, line_width=1.5)
            painter.setBrush(QBrush(colour))
            painter.setPen(Qt.NoPen)
            painter.drawEllipse(centre, 2.4, 2.4)

            self._draw_velocity_arrow(painter, centre, v_lateral, v_range, colour)

            # Identity assigned by association, not reported by the radar
            track_id = track.get('T_ID', index + 1)
            state = "MOVING" if moving else "STATIC"
            label = f"ID {track_id} {state}  {range_m:.1f} m  {ground:.1f} m/s"
            self._draw_label(painter, label, centre.x() + 13, centre.y() - 20, colour)

    def _draw_outside_objects(self, painter):
        """Tracks outside the active limit: grey outline and range only."""
        grey = QColor(self.c('text_dim'))
        grey.setAlpha(150)
        for obj in self.scene.outside:
            lateral, range_m = obj['lateral'], obj['range']
            if not self._in_view(lateral, range_m):
                continue
            centre = QPointF(self.to_pixel_x(lateral), self.to_pixel_y(range_m))
            heading, _ = self.object_heading(obj['v_range'], obj['v_lateral'])
            length, width = self.object_footprint(lateral, range_m)
            self._draw_oriented_box(painter, centre, length, width, heading,
                                    grey, fill_alpha=0, line_width=1.0)
            track_id = obj['id'] if obj['id'] is not None else "-"
            self._draw_label(painter, f"ID {track_id}  {range_m:.1f} m  outside limit",
                             centre.x() + 13, centre.y() - 20, grey)

    def _draw_scene_objects(self, painter):
        """The objects the operator asked for: filtered, closest first, limited."""
        config = self.scene.config
        for index, obj in enumerate(self.scene.objects):
            lateral, range_m = obj['lateral'], obj['range']
            if not self._in_view(lateral, range_m):
                continue
            centre = QPointF(self.to_pixel_x(lateral), self.to_pixel_y(range_m))
            colour = self.c('track' if obj['moving'] else 'track_static')
            if obj.get('ghost') or obj.get('coasting'):
                # Coasting: stitched object the radar missed this frame, kept
                # at its predicted position (Settings > Frame stitching).
                colour.setAlpha(150 if obj.get('ghost') else 110)

            in_zone = ((config.fcws_enabled and obj.get('in_fcws'))
                       or (config.mois_enabled and obj.get('in_mois')))
            halo = QColor(self.zc('mois_zone') if config.mois_enabled and obj.get('in_mois')
                          else self.zc('fcws_zone') if in_zone else colour)
            halo.setAlpha(70 if in_zone else 38)
            painter.setPen(Qt.NoPen)
            painter.setBrush(QBrush(halo))
            painter.drawEllipse(centre, 17 if in_zone else 15, 17 if in_zone else 15)

            heading, _ = self.object_heading(obj['v_range'], obj['v_lateral'])
            length, width = self.object_footprint(lateral, range_m)
            self._draw_oriented_box(painter, centre, length, width, heading,
                                    colour, fill_alpha=30, line_width=1.5)
            painter.setBrush(QBrush(colour))
            painter.setPen(Qt.NoPen)
            painter.drawEllipse(centre, 2.4, 2.4)
            self._draw_velocity_arrow(painter, centre, obj['v_lateral'], obj['v_range'], colour)

            # Identity assigned by association, not reported by the radar
            track_id = obj['id'] if obj['id'] is not None else index + 1
            state = "MOVING" if obj['moving'] else "STATIC"
            ttc = f"  TTC {obj['ttc']:.1f} s" if obj['ttc'] is not None else ""
            ghost = "  ghost" if obj.get('ghost') else ""
            ghost += "  coasting" if obj.get('coasting') else ""
            radar_ids = obj.get('fw_ids') or []
            if config.stitch_enabled and radar_ids and radar_ids != [obj['id']]:
                ghost += "  (radar " + ",".join(str(i) for i in radar_ids) + ")"
            label = f"ID {track_id} {state}  {range_m:.1f} m  {obj['ground_speed']:.1f} m/s{ttc}{ghost}"
            self._draw_label(painter, label, centre.x() + 13, centre.y() - 20, colour)

    # Seconds of travel the velocity arrow represents, and its pixel cap so a
    # fast closing target does not draw a line across the whole scene.
    VELOCITY_HORIZON_S = 0.6
    MAX_ARROW_PX = 90.0

    def _draw_velocity_arrow(self, painter, origin, v_lateral, v_range, colour):
        """Arrow showing where the target travels over the next VELOCITY_HORIZON_S."""
        if abs(v_lateral) < 0.05 and abs(v_range) < 0.05:
            return
        dx = self.metres_to_pixels_x(v_lateral * self.VELOCITY_HORIZON_S)
        dy = -self.metres_to_pixels_y(v_range * self.VELOCITY_HORIZON_S)
        span = (dx * dx + dy * dy) ** 0.5
        if span > self.MAX_ARROW_PX:
            scale = self.MAX_ARROW_PX / span
            dx, dy = dx * scale, dy * scale
        tip = QPointF(origin.x() + dx, origin.y() + dy)

        painter.setPen(QPen(colour, 1.6))
        painter.setBrush(Qt.NoBrush)
        painter.drawLine(origin, tip)

        dx, dy = tip.x() - origin.x(), tip.y() - origin.y()
        length = max((dx * dx + dy * dy) ** 0.5, 1e-6)
        if length < 6:
            return
        ux, uy = dx / length, dy / length
        head = 7.0
        left = QPointF(tip.x() - ux * head - uy * head * 0.45,
                       tip.y() - uy * head + ux * head * 0.45)
        right = QPointF(tip.x() - ux * head + uy * head * 0.45,
                        tip.y() - uy * head - ux * head * 0.45)
        painter.setBrush(QBrush(colour))
        painter.setPen(Qt.NoPen)
        painter.drawPolygon(QPolygonF([tip, left, right]))

    # Shortest range the bench radar has been observed to report. Below this
    # it returns a byte-identical value, so it is a clamp rather than a
    # measurement - a reading at the floor means "this close or closer", not a
    # distance. Confirm against the sensor's minimum-range specification.
    SENSOR_MIN_RANGE_M = 0.6

    # Default footprint when the radar reports no size for an object.
    DEFAULT_LENGTH_M = 4.5
    DEFAULT_WIDTH_M = 1.8
    STATIONARY_SPEED_MPS = 0.6

    def _ego(self):
        """Ego speed in m/s: the scene's (CAN or radar estimate), else the
        frame's, else None."""
        if self.scene is not None and self.scene.ego_known:
            return self.scene.ego_mps
        return self.ego_speed_mps

    def object_heading(self, v_long, v_lat):
        """Heading in radians, 0 = directly away from ego, measured toward +lateral.

        The radar reports velocity relative to the ego vehicle, so a car ahead
        travelling the same way shows a small negative longitudinal velocity.
        Adding ego speed back recovers the target's motion over the ground,
        which is a far better stand-in for orientation. Returns the heading and
        whether it came from absolute or relative motion - the caller labels it,
        because neither is a measured orientation.
        """
        ego = self._ego()
        if ego is not None:
            absolute_long = v_long + ego
            basis = "abs"
        else:
            absolute_long, basis = v_long, "rel"

        # Below the stationary threshold there is no direction of travel to
        # infer from, and a parked object still has an orientation we cannot
        # see. Report nothing rather than a heading built from noise.
        if math.hypot(absolute_long, v_lat) < self.STATIONARY_SPEED_MPS:
            return None, basis
        return math.atan2(v_lat, absolute_long), basis

    def dynamic_property(self, v_long, v_lat):
        """moving / stationary, derived from motion over the ground."""
        ego = self._ego()
        if ego is None:
            return "unknown"
        speed = math.hypot(v_long + ego, v_lat)
        return "stationary" if speed < self.STATIONARY_SPEED_MPS else "moving"

    def _draw_oriented_box(self, painter, centre, length_m, width_m, heading,
                           colour, fill_alpha=42, line_width=1.8):
        """Footprint rotated to the object's heading.

        Scene axes are anisotropic - lateral and range use different metres per
        pixel - so the corners are rotated in metres and only then converted to
        pixels. Rotating the pixel rectangle instead would shear the box.
        """
        half_l, half_w = length_m / 2.0, width_m / 2.0
        corners_m = [(+half_l, -half_w), (+half_l, +half_w),
                     (-half_l, +half_w), (-half_l, -half_w)]

        angle = 0.0 if heading is None else heading
        cos_a, sin_a = math.cos(angle), math.sin(angle)

        polygon = QPolygonF()
        for along, across in corners_m:
            d_long = along * cos_a - across * sin_a
            d_lat = along * sin_a + across * cos_a
            polygon.append(QPointF(centre.x() + self.metres_to_pixels_x(d_lat),
                                   centre.y() - self.metres_to_pixels_y(d_long)))

        fill = QColor(colour)
        fill.setAlpha(fill_alpha)
        painter.setBrush(QBrush(fill))
        painter.setPen(QPen(colour, line_width))
        painter.drawPolygon(polygon)

        # Short spur from the centre to the front face, marking which way it faces
        if heading is not None:
            nose_long, nose_lat = half_l * cos_a, half_l * sin_a
            painter.setPen(QPen(colour, line_width))
            painter.drawLine(centre, QPointF(
                centre.x() + self.metres_to_pixels_x(nose_lat),
                centre.y() - self.metres_to_pixels_y(nose_long)))

    def _draw_objects_of_interest(self, painter):
        if self.static_obj:
            self._draw_ooi(painter, self.static_obj, self.c('static_ooi'), "STATIC", square=True)
        if self.dynamic_obj:
            self._draw_ooi(painter, self.dynamic_obj, self.c('dynamic_ooi'), "MOVING", square=False)

    def _draw_ooi(self, painter, obj, colour, tag, square):
        lateral, range_m = obj['lateral'], obj['range']
        if not self._in_view(lateral, range_m):
            return
        centre = QPointF(self.to_pixel_x(lateral), self.to_pixel_y(range_m))

        glow = QColor(colour)
        glow.setAlpha(38)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(glow))
        painter.drawEllipse(centre, 21, 21)

        heading, _ = self.object_heading(obj['vx'], obj['vy'])
        length, width = self.object_footprint(lateral, range_m)
        self._draw_oriented_box(painter, centre, length, width, heading,
                                colour, fill_alpha=60, line_width=2.0)

        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(colour))
        painter.drawEllipse(centre, 2.6, 2.6)

        self._draw_velocity_arrow(painter, centre, obj['vy'], obj['vx'], colour)

        label = f"{tag}  {range_m:.1f} / {lateral:+.1f} m"
        self._draw_label(painter, label, centre.x() + 14, centre.y() + 10, colour)

    def object_footprint(self, lateral, range_m, max_gap_m=3.0):
        """Length and width from the nearest cluster's extent, else a default.

        The radar sends no object dimensions, so a cluster sitting on top of the
        object is the only size evidence available.
        """
        best, best_gap = None, max_gap_m
        for cluster in self.clusters:
            try:
                gap = math.hypot(float(cluster.get('C_X', 0.0)) - lateral,
                                 float(cluster.get('C_Y', 0.0)) - range_m)
            except (TypeError, ValueError):
                continue
            if gap < best_gap:
                best, best_gap = cluster, gap

        if best is None:
            return self.DEFAULT_LENGTH_M, self.DEFAULT_WIDTH_M
        length = float(best.get('C_SY', 0.0) or 0.0) or self.DEFAULT_LENGTH_M
        width = float(best.get('C_SX', 0.0) or 0.0) or self.DEFAULT_WIDTH_M
        return max(length, 1.0), max(width, 0.6)

    def _draw_label(self, painter, text, x, y, colour):
        painter.setFont(QFont("Helvetica Neue", 8, QFont.DemiBold))
        metrics = QFontMetrics(painter.font())
        width = metrics.horizontalAdvance(text) + 10
        height = metrics.height() + 4

        rect = self.plot_rect()
        x = min(x, rect.right() - width - 2)
        y = max(y, rect.top() + 2)

        box = QRectF(x, y, width, height)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(self.c('label_bg', LABEL_BG_ALPHA[self.theme])))
        painter.drawRoundedRect(box, 3, 3)
        painter.setPen(QPen(colour))
        painter.drawText(box, Qt.AlignCenter, text)

    def _draw_ego(self, painter):
        """Ego vehicle marker sitting at the origin of the scene."""
        rect = self.plot_rect()
        x = self.to_pixel_x(0.0)
        y = rect.bottom()

        body = QPolygonF([
            QPointF(x, y - 13),
            QPointF(x - 8, y + 3),
            QPointF(x, y - 1),
            QPointF(x + 8, y + 3),
        ])
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.setPen(QPen(self.c('ego'), 1.3))
        fill = QColor(self.c('ego'))
        fill.setAlpha(70)
        painter.setBrush(QBrush(fill))
        painter.drawPolygon(body)

    def _draw_legend(self, painter):
        entries = [
            (self.c('point_near'), "closing"),
            (self.c('point_still'), "static"),
            (self.c('point_away'), "opening"),
            (self.c('track'), "moving track"),
            (self.c('track_static'), "static track"),
            (self.c('coverage'), "area covered"),
            (self.c('dynamic_ooi'), "object of interest"),
            (self.c('text_dim'), "ghost (hollow)"),
        ]
        painter.setFont(QFont("Helvetica Neue", 8))
        metrics = QFontMetrics(painter.font())

        rect = self.plot_rect()
        x = rect.left() + 10
        y = rect.top() + 10
        swatch = 7

        total = sum(metrics.horizontalAdvance(text) + swatch + 16 for _, text in entries)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(self.c('label_bg', LABEL_BG_ALPHA[self.theme] - 15)))
        painter.drawRoundedRect(QRectF(x - 6, y - 5, total + 8, 20), 4, 4)

        for colour, text in entries:
            painter.setPen(Qt.NoPen)
            painter.setBrush(QBrush(colour))
            painter.drawEllipse(QPointF(x + swatch / 2, y + 5), swatch / 2, swatch / 2)
            painter.setPen(QPen(self.c('text_mid')))
            painter.drawText(QRectF(x + swatch + 5, y - 2, metrics.horizontalAdvance(text) + 6, 15),
                             Qt.AlignLeft | Qt.AlignVCenter, text)
            x += metrics.horizontalAdvance(text) + swatch + 16

    def _in_view(self, lateral, range_m):
        return (abs(lateral) <= self.half_width + 2.0
                and -1.0 <= range_m <= self.max_range + 2.0)

    # ── Interaction ────────────────────────────────────────────────────────

    def wheelEvent(self, event):
        """Scroll to zoom the range axis."""
        steps = event.angleDelta().y() / 120.0
        if not steps:
            return
        factor = 0.9 ** steps
        self.max_range = max(20.0, min(300.0, self.max_range * factor))
        self.grid_step = 5.0 if self.max_range <= 60 else (
            10.0 if self.max_range <= 160 else 25.0)
        self._grid_cache = None
        self.update()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._grid_cache = None


class ScatterPanel(QWidget):
    """Range against Doppler or azimuth, drawn from the recent point history.

    The radar sends a sparse point list over CAN, not the range-Doppler or
    range-azimuth heatmap, so these panels plot detections rather than
    intensity. Older frames fade so a moving target leaves a short trail.
    """

    MARGIN_LEFT = 40
    MARGIN_RIGHT = 12
    MARGIN_TOP = 28
    MARGIN_BOTTOM = 32

    def __init__(self, title, x_label, x_key, x_limit=None,
                 theme=DEFAULT_THEME, parent=None):
        super(ScatterPanel, self).__init__(parent)
        self.setMinimumSize(260, 220)
        self.title = title
        self.x_label = x_label
        self.x_key = x_key          # 'doppler' or 'azimuth'
        self.fixed_x_limit = x_limit
        self.theme = theme
        self.scene = None
        # Axis limits only grow, so the scale does not jump frame to frame
        self.x_limit = x_limit or 3.0
        self.range_limit = 20.0

    def c(self, role, alpha=None):
        return theme_colour(self.theme, role, alpha)

    def set_theme(self, theme):
        self.theme = theme
        self.update()

    def set_scene(self, scene):
        self.scene = scene
        for frame in scene.history:
            for point in frame:
                self.range_limit = max(self.range_limit,
                                       nice_ceiling(point['radial'] * 1.05))
                if self.fixed_x_limit is None:
                    self.x_limit = max(self.x_limit,
                                       nice_ceiling(abs(point[self.x_key]) * 1.2))
        self.update()

    def reset_scale(self):
        self.x_limit = self.fixed_x_limit or 3.0
        self.range_limit = 20.0
        self.update()

    def plot_rect(self):
        return QRectF(self.MARGIN_LEFT, self.MARGIN_TOP,
                      max(1, self.width() - self.MARGIN_LEFT - self.MARGIN_RIGHT),
                      max(1, self.height() - self.MARGIN_TOP - self.MARGIN_BOTTOM))

    def to_pixel(self, x_value, range_m):
        rect = self.plot_rect()
        px = rect.center().x() + (x_value / self.x_limit) * rect.width() / 2.0
        py = rect.bottom() - (range_m / self.range_limit) * rect.height()
        return QPointF(px, py)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), self.c('bg_deep'))
        rect = self.plot_rect()
        painter.fillRect(rect, self.c('bg_plot'))
        painter.setFont(QFont("Helvetica Neue", 8))

        # Grid: five range lines, and x ticks at quarters of the limit
        for i in range(0, 5):
            range_m = self.range_limit * i / 4.0
            y = self.to_pixel(0, range_m).y()
            painter.setPen(QPen(self.c('grid_minor'), 1))
            painter.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
            painter.setPen(QPen(self.c('text_dim')))
            painter.drawText(QRectF(0, y - 8, self.MARGIN_LEFT - 5, 16),
                             Qt.AlignRight | Qt.AlignVCenter, f"{range_m:g}")
        for i in range(-2, 3):
            x_value = self.x_limit * i / 2.0
            x = self.to_pixel(x_value, 0).x()
            painter.setPen(QPen(self.c('axis_line') if i == 0 else self.c('grid_minor'), 1))
            painter.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
            painter.setPen(QPen(self.c('text_dim')))
            painter.drawText(QRectF(x - 25, rect.bottom() + 3, 50, 14),
                             Qt.AlignCenter, f"{x_value:g}")

        painter.setPen(QPen(self.c('panel_border'), 1))
        painter.drawRect(rect)
        painter.setPen(QPen(self.c('text_mid')))
        painter.setFont(QFont("Helvetica Neue", 9, QFont.DemiBold))
        painter.drawText(QRectF(rect.left(), 4, rect.width(), 18),
                         Qt.AlignCenter, self.title.upper())
        painter.setFont(QFont("Helvetica Neue", 8))
        painter.setPen(QPen(self.c('text_dim')))
        painter.drawText(QRectF(rect.left(), rect.bottom() + 16, rect.width(), 14),
                         Qt.AlignCenter, self.x_label)
        painter.drawText(QRectF(2, 4, self.MARGIN_LEFT, 18),
                         Qt.AlignLeft | Qt.AlignVCenter, "m")

        if self.scene is not None:
            painter.setRenderHint(QPainter.Antialiasing, True)
            painter.setClipRect(rect)
            self._draw_history(painter)
            self._draw_tracks(painter)
        painter.end()

    def _draw_history(self, painter):
        frames = list(self.scene.history)
        painter.setPen(Qt.NoPen)
        for age, frame in enumerate(reversed(frames)):
            alpha = int(235 * (1.0 - age / max(len(frames), 1)) ** 1.5) + 20
            radius = 3.4 if age == 0 else 2.4
            for point in frame:
                if not point.get('visible', True):
                    continue
                inside = point.get('in_limit', True)
                colour = QColor(self.c(class_role(point) if inside else 'text_dim'))
                colour.setAlpha(alpha if inside else min(alpha, 90))
                painter.setBrush(QBrush(colour))
                painter.drawEllipse(self.to_pixel(point[self.x_key], point['radial']),
                                    radius, radius)

    def _draw_tracks(self, painter):
        painter.setBrush(Qt.NoBrush)
        for track in self.scene.objects:
            if self.x_key == 'doppler':
                # Radial component of the track's relative velocity
                radial = max(track['radial'], 1e-6)
                x_value = (track['v_lateral'] * track['lateral']
                           + track['v_range'] * track['range']) / radial
            else:
                x_value = track['azimuth']
            role = 'track' if track['moving'] else 'track_static'
            painter.setPen(QPen(self.c(role), 1.6))
            painter.drawEllipse(self.to_pixel(x_value, track['radial']), 7, 7)


class DataTableWidget(QFrame):
    """Compact readout card: a title above one row of values."""

    def __init__(self, title, headers, parent=None):
        super(DataTableWidget, self).__init__(parent)
        self.setObjectName("card")
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)

        layout = QVBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        title_label = QLabel(title.upper())
        title_label.setObjectName("cardTitle")
        title_label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        layout.addWidget(title_label)
        self._title = title_label
        self._base_title = title.upper()
        self._accent = QBrush(QColor('#E6EDF7'))
        self._stale_colour = QBrush(QColor('#6A7A92'))

        self.table = QTableWidget(1, len(headers))
        self.table.setHorizontalHeaderLabels(headers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        self.table.setFixedHeight(52)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setFocusPolicy(Qt.NoFocus)
        self.table.setSelectionMode(QTableWidget.NoSelection)
        self.table.setShowGrid(False)
        layout.addWidget(self.table)
        self.setLayout(layout)

        self.table_items = []
        for column in range(len(headers)):
            item = QTableWidgetItem("—")
            item.setTextAlignment(Qt.AlignCenter)
            self.table.setItem(0, column, item)
            self.table_items.append(item)

    def update_data(self, data_list):
        for column, value in enumerate(data_list):
            if column < len(self.table_items):
                self.table_items[column].setText(str(value))

    def set_stale(self, stale, age=None):
        """Mark the card as showing a value that stopped arriving.

        Object messages are sent only while the radar has something to report,
        so a panel can keep displaying a reading long after the object has
        gone. Holding the last value silently makes a stale number
        indistinguishable from a live one.
        """
        self._title.setText(self._base_title if not stale
                            else f"{self._base_title}   ·   STALE {age:.0f}s")
        self._title.setProperty("stale", "yes" if stale else "no")
        self._title.style().unpolish(self._title)
        self._title.style().polish(self._title)
        for item in self.table_items:
            item.setForeground(QBrush(self._stale_colour if stale
                                      else self._accent))

    def set_accent(self, colour):
        self._accent = QBrush(colour)
        for item in self.table_items:
            item.setForeground(self._accent)


class AttributeCard(QFrame):
    """Key/value readout for one object, in the order of the object spec.

    Fields the radar does not transmit are shown as em-dashes rather than
    omitted: a missing attribute is information, and hiding the row would make
    the gap invisible.
    """

    def __init__(self, title, fields, parent=None):
        super(AttributeCard, self).__init__(parent)
        self.setObjectName("card")

        layout = QVBoxLayout()
        layout.setContentsMargins(0, 0, 0, 8)
        layout.setSpacing(0)

        title_label = QLabel(title.upper())
        title_label.setObjectName("cardTitle")
        layout.addWidget(title_label)
        self._title = title_label
        self._base_title = title.upper()

        self.value_labels = {}
        for key, caption in fields:
            row = QWidget()
            row_layout = QHBoxLayout()
            row_layout.setContentsMargins(12, 1, 12, 1)
            row_layout.setSpacing(6)
            row.setLayout(row_layout)

            name = QLabel(caption)
            name.setObjectName("attrName")
            value = QLabel("—")
            value.setObjectName("attrValue")
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

            row_layout.addWidget(name)
            row_layout.addStretch()
            row_layout.addWidget(value)
            layout.addWidget(row)

            self.value_labels[key] = value

        self.setLayout(layout)

    def set_stale(self, stale, age=None):
        self._title.setText(self._base_title if not stale
                            else f"{self._base_title}   ·   STALE {age:.0f}s")
        self._title.setProperty("stale", "yes" if stale else "no")
        self._title.style().unpolish(self._title)
        self._title.style().polish(self._title)
        for label in self.value_labels.values():
            label.setProperty("stale", "yes" if stale else "no")
            label.style().unpolish(label)
            label.style().polish(label)

    def update_values(self, values):
        for key, label in self.value_labels.items():
            value = values.get(key)
            label.setText("—" if value in (None, "") else str(value))
            label.setProperty("missing", "yes" if value in (None, "") else "no")
            label.style().unpolish(label)
            label.style().polish(label)


def chip(text, tooltip, checked=False):
    """A toggle button styled as a chip."""
    button = QPushButton(text)
    button.setObjectName("chip")
    button.setCheckable(True)
    button.setChecked(checked)
    button.setCursor(Qt.PointingHandCursor)
    button.setToolTip(tooltip)
    button.setFixedHeight(26)
    return button


class ControlCard(QFrame):
    """Top card: what is shown (count and extent) and the toggles that decide it."""

    changed = pyqtSignal()

    def __init__(self, config, parent=None):
        super(ControlCard, self).__init__(parent)
        self.setObjectName("card")
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        self.config = config

        layout = QHBoxLayout()
        layout.setContentsMargins(14, 8, 14, 8)
        layout.setSpacing(16)
        self.setLayout(layout)

        self.stat_labels = {}
        for key, caption in (('count', "OBJECTS"), ('lat', "LAT min / max  m"),
                             ('long', "LONG min / max  m")):
            box = QVBoxLayout()
            box.setSpacing(0)
            value = QLabel("—")
            value.setObjectName("statValue")
            label = QLabel(caption)
            label.setObjectName("caption")
            box.addWidget(value)
            box.addWidget(label)
            layout.addLayout(box)
            self.stat_labels[key] = value

        layout.addSpacing(8)
        self.toggles = {
            'show_ghosts': chip("GHOSTS", "Show detections the ghost rules flag (drawn hollow)"),
            'show_static': chip("STEADY", "Show static objects"),
            'show_moving': chip("MOVING", "Show moving objects"),
            'closest_only': chip("CLOSEST ONLY", "Show only the closest object"),
            'stitch_enabled': chip("STITCH", "Frame stitching: keep one object per target across frames "
                                             "(merge duplicate tracks, bridge radar ID changes, coast short dropouts)"),
        }
        for key, button in self.toggles.items():
            button.setChecked(getattr(config, key))
            button.toggled.connect(lambda on, k=key: self._set(k, on))
            layout.addWidget(button)

        # Modes are mutually exclusive: one is always active, and its area
        # (Settings) is the detection limit - objects outside it are grey.
        layout.addSpacing(10)
        self.mode_buttons = {
            'normal': chip("NORMAL", "Normal radar view: objects inside the Normal range/width limit (Settings)"),
            'fcws': chip("FCWS", "Forward collision view: only objects in the FCWS corridor; alarm bands, 0x510/0x590"),
            'mois': chip("MOIS", "Moving-off view: only objects in the MOIS zone"),
        }
        self.mode_group = QButtonGroup(self)
        self.mode_group.setExclusive(True)
        for mode, button in self.mode_buttons.items():
            self.mode_group.addButton(button)
            button.setChecked(active_mode(config) == mode)
            button.toggled.connect(lambda on, m=mode: on and self._set_mode(m))
            layout.addWidget(button)

        layout.addSpacing(10)
        limit_caption = QLabel("MAX OBJECTS")
        limit_caption.setObjectName("caption")
        layout.addWidget(limit_caption)
        self.limit = QSpinBox()
        self.limit.setRange(1, MAX_TRACKED_OBJ)
        self.limit.setValue(config.max_objects)
        self.limit.setToolTip(f"Closest N objects; the radar tracks at most {MAX_TRACKED_OBJ}")
        self.limit.valueChanged.connect(lambda v: self._set('max_objects', v))
        layout.addWidget(self.limit)
        layout.addStretch()

    def _set(self, key, value):
        setattr(self.config, key, value)
        self.limit.setEnabled(not self.config.closest_only)
        self.changed.emit()

    def _set_mode(self, mode):
        self.config.fcws_enabled = mode == 'fcws'
        self.config.mois_enabled = mode == 'mois'
        self.changed.emit()

    def sync(self, config):
        """Reflect a config changed elsewhere (settings dialog)."""
        self.config = config
        for key, button in self.toggles.items():
            button.blockSignals(True)
            button.setChecked(getattr(config, key))
            button.blockSignals(False)
        for mode, button in self.mode_buttons.items():
            button.blockSignals(True)
            button.setChecked(active_mode(config) == mode)
            button.blockSignals(False)
        self.limit.blockSignals(True)
        self.limit.setValue(config.max_objects)
        self.limit.blockSignals(False)
        self.limit.setEnabled(not config.closest_only)

    def update_stats(self, stats):
        fmt = lambda v: "—" if v is None else f"{v:+.1f}"
        self.stat_labels['count'].setText(str(stats['count']))
        self.stat_labels['lat'].setText(f"{fmt(stats['lat_min'])} / {fmt(stats['lat_max'])}")
        self.stat_labels['long'].setText(f"{fmt(stats['long_min'])} / {fmt(stats['long_max'])}")


class ObjectTableCard(QFrame):
    """Per-object readout: position, relative velocity and TTC.

    X is longitudinal and Y lateral, as in the DBC and the other cards.
    """

    HEADERS = ["ID", "X m", "Y m", "Vrel X", "Vrel Y", "TTC s", "ZONE"]
    ROW_HEIGHT = 22

    def __init__(self, parent=None):
        super(ObjectTableCard, self).__init__(parent)
        self.setObjectName("card")
        layout = QVBoxLayout()
        layout.setContentsMargins(0, 0, 0, 6)
        layout.setSpacing(0)
        self.setLayout(layout)
        title = QLabel("OBJECTS  ·  CLOSEST FIRST")
        title.setObjectName("cardTitle")
        layout.addWidget(title)

        self.table = QTableWidget(0, len(self.HEADERS))
        self.table.setObjectName("objectTable")
        self.table.setHorizontalHeaderLabels(self.HEADERS)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setDefaultSectionSize(self.ROW_HEIGHT)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setFocusPolicy(Qt.NoFocus)
        self.table.setSelectionMode(QTableWidget.NoSelection)
        self.table.setShowGrid(False)
        layout.addWidget(self.table)
        self._accent = QColor('#E6EDF7')
        self._fit(1)

    def set_accent(self, colour):
        self._accent = QColor(colour)

    def _fit(self, rows):
        # Grow with the object count up to 8 rows, then scroll
        shown = max(1, min(rows, 8))
        self.table.setFixedHeight(24 + shown * self.ROW_HEIGHT)

    def update_objects(self, objects, config):
        self.table.setRowCount(len(objects))
        for row, obj in enumerate(objects):
            zone = []
            if config.fcws_enabled and obj.get('in_fcws'):
                zone.append("FCWS")
            if config.mois_enabled and obj.get('in_mois'):
                zone.append("MOIS")
            values = [
                "—" if obj['id'] is None else str(obj['id']),
                f"{obj['range']:.2f}", f"{obj['lateral']:+.2f}",
                f"{obj['v_range']:+.2f}", f"{obj['v_lateral']:+.2f}",
                "—" if obj['ttc'] is None else f"{obj['ttc']:.1f}",
                " ".join(zone) or ("ghost" if obj.get('ghost') else ""),
            ]
            for column, text in enumerate(values):
                item = self.table.item(row, column)
                if item is None:
                    item = QTableWidgetItem()
                    item.setTextAlignment(Qt.AlignCenter)
                    self.table.setItem(row, column, item)
                item.setText(text)
                item.setForeground(QBrush(self._accent))
        self._fit(len(objects))


class SettingsDialog(QDialog):
    """Ghost rules, zone geometry and zone colours."""

    def __init__(self, config, zone_colours, theme, parent=None):
        super(SettingsDialog, self).__init__(parent)
        self.setWindowTitle("Visualizer settings")
        self.config = SceneConfig.from_dict(config.as_dict())
        self.zone_colours = dict(zone_colours)
        self.theme = theme
        root = QVBoxLayout()
        self.setLayout(root)

        def spin(value, lo, hi, step=0.1, decimals=2, suffix=" m"):
            box = QDoubleSpinBox()
            box.setRange(lo, hi)
            box.setSingleStep(step)
            box.setDecimals(decimals)
            box.setSuffix(suffix)
            box.setValue(value)
            return box

        def ispin(value, lo, hi, suffix=""):
            box = QSpinBox()
            box.setRange(lo, hi)
            box.setSuffix(suffix)
            box.setValue(value)
            return box

        c = self.config
        ghosts = QGroupBox("Ghost rules  (a point is a ghost if any ticked rule applies)")
        form = QFormLayout()
        ghosts.setLayout(form)
        self.ghost_untracked = QCheckBox("No radar track within")
        self.ghost_untracked.setChecked(c.ghost_untracked)
        self.ghost_radius = spin(c.ghost_track_radius_m, 0.2, 10.0)
        form.addRow(self.ghost_untracked, self.ghost_radius)
        self.ghost_short = QCheckBox("Seen in fewer than")
        self.ghost_short.setChecked(c.ghost_short_lived)
        row = QHBoxLayout()
        self.ghost_min = ispin(c.ghost_min_frames, 1, 30, " frames")
        self.ghost_window = ispin(c.ghost_window, 1, 30, " frames")
        row.addWidget(self.ghost_min)
        row.addWidget(QLabel("of the last"))
        row.addWidget(self.ghost_window)
        form.addRow(self.ghost_short, row)
        root.addWidget(ghosts)

        zones = QGroupBox("Zones")
        form = QFormLayout()
        zones.setLayout(form)
        self.fcws_half = spin(c.fcws_half_width_m, 0.2, 10.0)
        self.fcws_min = spin(c.fcws_min_range_m, 0.0, 50.0)
        self.fcws_max = spin(c.fcws_max_range_m, 1.0, 200.0, step=1.0, decimals=1)
        self.mois_half = spin(c.mois_half_width_m, 0.2, 10.0)
        self.mois_len = spin(c.mois_length_m, 0.2, 20.0)
        self.normal_range = spin(c.normal_max_range_m, 1.0, 300.0, step=1.0, decimals=1)
        self.normal_half = spin(c.normal_half_width_m, 0.5, 150.0, step=0.5, decimals=1)
        form.addRow("FCWS corridor half-width", self.fcws_half)
        form.addRow("FCWS from", self.fcws_min)
        form.addRow("FCWS to", self.fcws_max)
        form.addRow("MOIS zone half-width", self.mois_half)
        form.addRow("MOIS zone length", self.mois_len)
        form.addRow("NORMAL max range", self.normal_range)
        form.addRow("NORMAL half-width", self.normal_half)
        note = QLabel("MOIS defaults are placeholders: set them to the vehicle's MOIS specification.")
        note.setWordWrap(True)
        note.setObjectName("caption")
        form.addRow(note)
        root.addWidget(zones)

        stitch = QGroupBox("Frame stitching")
        form = QFormLayout()
        stitch.setLayout(form)
        self.stitch_on = QCheckBox("One object per target across frames")
        self.stitch_on.setChecked(c.stitch_enabled)
        self.stitch_gate = spin(c.stitch_gate_m, 0.1, 5.0)
        self.stitch_merge = spin(c.stitch_merge_m, 0.0, 3.0)
        self.stitch_coast = ispin(c.stitch_coast_frames, 0, 50, " frames")
        self.stitch_len = spin(c.stitch_vehicle_length_m, 0.0, 10.0)
        self.stitch_wid = spin(c.stitch_vehicle_width_m, 0.0, 3.0)
        form.addRow(self.stitch_on)
        form.addRow("Re-link a lost object within", self.stitch_gate)
        form.addRow("Merge same-frame tracks closer than", self.stitch_merge)
        form.addRow("Keep a missed object for", self.stitch_coast)
        form.addRow("One vehicle: length", self.stitch_len)
        form.addRow("One vehicle: width", self.stitch_wid)
        note = QLabel("A new radar track ID inside the gate of an object lost in the last frames "
                      "keeps that object's ID. Coasting objects are drawn faded. 12.5 frames = 1 s. "
                      "Moving tracks (over 1.5 m/s relative) inside one vehicle box that move alike "
                      "are one object; 0 turns the box off.")
        note.setWordWrap(True)
        note.setObjectName("caption")
        form.addRow(note)
        root.addWidget(stitch)

        mount = QGroupBox("Radar mounting and speed")
        form = QFormLayout()
        mount.setLayout(form)
        self.az_offset = spin(c.azimuth_offset_deg, -30.0, 30.0, step=0.5, decimals=1, suffix=" deg")
        self.in_path = spin(c.in_path_half_width_m, 0.0, 10.0)
        self.vmax = spin(c.vmax_mps, 0.0, 100.0, step=0.01, decimals=2, suffix=" m/s")
        self.ego_mode = QComboBox()
        self.ego_mode.addItems(["CAN (CCVS) if present, else estimate from radar",
                                "Always estimate from radar",
                                "CAN (CCVS) only"])
        self.ego_mode.setCurrentIndex(c.ego_mode)
        form.addRow("Azimuth correction (+ = right)", self.az_offset)
        form.addRow("In-path half-width (listed first)", self.in_path)
        form.addRow("Radar Doppler limit", self.vmax)
        form.addRow("Ego speed", self.ego_mode)
        note = QLabel("Azimuth correction: if a target straight ahead shows left of centre, enter a "
                      "positive value. Doppler limit: 15.17 m/s (54.6 km/h) for Orion v0.5; relative "
                      "speeds beyond it wrap. The radar estimate takes ego speed from parked cars, "
                      "poles and the road edge, so no vehicle CAN is needed.")
        note.setWordWrap(True)
        note.setObjectName("caption")
        form.addRow(note)
        root.addWidget(mount)

        coverage = QGroupBox("Area covered")
        form = QFormLayout()
        coverage.setLayout(form)
        self.coverage_trim = spin(c.coverage_trim_pct, 0.0, 10.0, step=0.5, decimals=1, suffix=" %")
        form.addRow("Ignore at each edge of the outline", self.coverage_trim)
        note = QLabel("0 % = the outline reaches every detection. "
                      "FURTHEST always shows the furthest detection that is not a ghost.")
        note.setWordWrap(True)
        note.setObjectName("caption")
        form.addRow(note)
        root.addWidget(coverage)

        colours = QGroupBox("Zone colours")
        form = QFormLayout()
        colours.setLayout(form)
        self.colour_buttons = {}
        for role, label in ZONE_ROLES:
            button = QPushButton()
            button.setFixedSize(90, 22)
            button.clicked.connect(lambda _, r=role: self._pick(r))
            self.colour_buttons[role] = button
            form.addRow(label, button)
        reset = QPushButton("Theme defaults")
        reset.clicked.connect(self._reset_colours)
        form.addRow("", reset)
        root.addWidget(colours)
        self._paint_buttons()

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self._accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)

    def _current(self, role):
        return self.zone_colours.get(role) or THEMES[self.theme][role]

    def _paint_buttons(self):
        for role, button in self.colour_buttons.items():
            colour = self._current(role)
            button.setText(colour.upper())
            button.setStyleSheet(f"background-color: {colour}; color: #000000;")

    def _pick(self, role):
        colour = QColorDialog.getColor(QColor(self._current(role)), self, "Zone colour")
        if colour.isValid():
            self.zone_colours[role] = colour.name()
            self._paint_buttons()

    def _reset_colours(self):
        self.zone_colours = {}
        self._paint_buttons()

    def _accept(self):
        c = self.config
        c.ghost_untracked = self.ghost_untracked.isChecked()
        c.ghost_track_radius_m = self.ghost_radius.value()
        c.ghost_short_lived = self.ghost_short.isChecked()
        c.ghost_min_frames = self.ghost_min.value()
        c.ghost_window = self.ghost_window.value()
        c.fcws_half_width_m = self.fcws_half.value()
        c.fcws_min_range_m = self.fcws_min.value()
        c.fcws_max_range_m = max(self.fcws_max.value(), self.fcws_min.value() + 0.5)
        c.mois_half_width_m = self.mois_half.value()
        c.mois_length_m = self.mois_len.value()
        c.normal_max_range_m = self.normal_range.value()
        c.normal_half_width_m = self.normal_half.value()
        c.coverage_trim_pct = self.coverage_trim.value()
        c.stitch_enabled = self.stitch_on.isChecked()
        c.stitch_gate_m = self.stitch_gate.value()
        c.stitch_merge_m = self.stitch_merge.value()
        c.stitch_coast_frames = self.stitch_coast.value()
        c.stitch_vehicle_length_m = self.stitch_len.value()
        c.stitch_vehicle_width_m = self.stitch_wid.value()
        c.azimuth_offset_deg = self.az_offset.value()
        c.in_path_half_width_m = self.in_path.value()
        c.vmax_mps = self.vmax.value()
        c.ego_mode = self.ego_mode.currentIndex()
        c.clamp()
        self.accept()


class RadarVisualizerMainWindow(QMainWindow):
    """Main window: radar scene on the left, readouts on the right."""

    # Frames without an alarm message before the banner clears
    ALARM_CLEAR_FRAMES = 4

    def __init__(self, theme=None, play=None, can_source="kvaser", can_channel="0",
                 record_dir="recordings"):
        super(RadarVisualizerMainWindow, self).__init__()
        self.setWindowTitle("Orion Radar Visualizer")
        self.setGeometry(40, 40, 1800, 980)

        self.settings = QSettings("Starkenn", "OrionRadarVisualizer")
        stored = self.settings.value("theme", DEFAULT_THEME)
        self.theme = theme or (stored if stored in THEMES else DEFAULT_THEME)
        self.config = SceneConfig.from_dict(self._load_json("scene_config"))
        self.zone_colours = {role: colour for role, colour in self._load_json("zone_colours").items()
                             if role in dict(ZONE_ROLES) and QColor(colour).isValid()}

        # Ego speed to the radar, and recording of what is shown
        self.ccvs = CcvsSender(source=can_source, channel=can_channel)
        self.recorder = SessionRecorder(record_dir)
        self.playback = None

        # USB camera recorded beside the radar (CAMERA button)
        try:
            self.camera_cfg = json.loads(self.settings.value("camera", "{}") or "{}")
        except (TypeError, ValueError):
            self.camera_cfg = {}
        self.camera_worker = None
        self.camera_window = None
        self.camera_replay = None      # [(t, jpg path)] when replaying a session
        self.camera_replay_mount = None

        self._frame_times = deque(maxlen=40)
        self._frames_seen = 0
        self._frames_without_alarm = 0
        self._connected = False
        self._radar_cycle = None
        self._cycle_ever_nonzero = False
        # When each section last carried data, so a panel can say when the
        # value on it stopped being refreshed.
        self._last_seen = {}
        # Classification, point history and coverage, shared by every view
        self.scene = SceneModel(config=self.config)

        self.setup_ui()

        if play:
            self.socket_thread = None
            self.start_playback(play)
        else:
            self.socket_thread = SocketClientThread()
            self.socket_thread.data_received.connect(self.update_with_json)
            self.socket_thread.connection_changed.connect(self.set_connected)
            self.socket_thread.start()
            # Camera set up in an earlier run: start it again
            if (camera_capture is not None and camera_capture.cv2 is not None
                    and self.camera_cfg.get("enabled") and self.camera_cfg.get("index") is not None):
                QTimer.singleShot(500, self._start_camera)

        self.status_timer = QTimer()
        self.status_timer.timeout.connect(self.refresh_status)
        self.status_timer.start(200)

    def c(self, role, alpha=None):
        """Colour for a role in the active theme."""
        return theme_colour(self.theme, role, alpha)

    def toggle_theme(self):
        self.apply_theme('light' if self.theme == 'dark' else 'dark')

    def apply_theme(self, theme):
        """Switch palette, restyle every widget and remember the choice."""
        if theme not in THEMES:
            return
        self.theme = theme
        self.settings.setValue("theme", theme)

        self.setStyleSheet(build_style_sheet(theme))
        self.plot_widget.set_theme(theme)
        for panel in (self.doppler_panel, self.azimuth_panel):
            panel.set_theme(theme)
        self.theme_button.setText("LIGHT" if theme == 'dark' else "DARK")
        self._apply_table_accents()

        for widget in (self.connection_label, self.alarm_banner, self.theme_button,
                       self.reset_button, self.record_button, self.settings_button,
                       self.ccvs_button):
            self._restyle(widget)

    # ── Settings ───────────────────────────────────────────────────────────

    def _load_json(self, key):
        try:
            value = json.loads(self.settings.value(key, "{}") or "{}")
            return value if isinstance(value, dict) else {}
        except (TypeError, ValueError):
            return {}

    def on_config_changed(self):
        """Toggles or settings changed: re-apply to the current frame and keep them."""
        self.config.clamp()
        self.scene.set_config(self.config)
        self.settings.setValue("scene_config", json.dumps(self.config.as_dict()))
        self._refresh_scene_views()

    def open_settings(self):
        dialog = SettingsDialog(self.config, self.zone_colours, self.theme, self)
        if dialog.exec_() != QDialog.Accepted:
            return
        self.config = dialog.config
        self.zone_colours = dialog.zone_colours
        self.plot_widget.zone_colours = self.zone_colours
        self.settings.setValue("zone_colours", json.dumps(self.zone_colours))
        self.control_card.sync(self.config)
        self.on_config_changed()

    def _update_coverage_card(self):
        share = 100.0 - 2 * self.config.coverage_trim_pct
        card = self.coverage_table
        card._base_title = f"AREA COVERED  ·  {share:.0f}% OUTLINE"
        card._title.setText(card._base_title)
        extent = self.scene.coverage_extent()
        furthest = self.scene.furthest_real
        card.update_data([
            "—" if not extent else f"{extent[0]:+.0f}",
            "—" if not extent else f"{extent[1]:+.0f}",
            "—" if not extent else f"{extent[2]:.0f}",
            "—" if not furthest else f"{furthest[0]:.1f}",
        ])

    def _refresh_scene_views(self):
        self._update_coverage_card()
        self.control_card.update_stats(self.scene.object_stats())
        self.object_table.update_objects(self.scene.objects, self.config)
        self.plot_widget.update()
        for panel in (self.doppler_panel, self.azimuth_panel):
            panel.update()

    # ── Ego speed to the radar ─────────────────────────────────────────────

    def toggle_ccvs(self, on):
        if on:
            self.ccvs.set_speed_kmh(self.speed_input.value())
            try:
                self.ccvs.start()
            except Exception as e:
                self.ccvs_button.blockSignals(True)
                self.ccvs_button.setChecked(False)
                self.ccvs_button.blockSignals(False)
                self.ccvs_button.setToolTip(f"Could not open the CAN adapter: {e}")
                self.ccvs_button.setText("SEND FAILED")
                return
            self.ccvs_button.setText("SENDING")
            self.ccvs_button.setToolTip("Sending CCVS every 100 ms; click to stop")
        else:
            self.ccvs.stop()
            self.ccvs_button.setText("SEND SPEED")
            self.ccvs_button.setToolTip("Send this ego speed to the radar as J1939 CCVS")

    # ── Recording and replay ───────────────────────────────────────────────

    # ── Camera ─────────────────────────────────────────────────────────────

    def camera_mount(self):
        if self.camera_replay_mount is not None:
            return self.camera_replay_mount
        if camera_capture is None or not self.camera_cfg.get("mount"):
            return None
        return camera_capture.CameraMount.from_dict(self.camera_cfg["mount"])

    def open_camera(self):
        """CAMERA: pick the camera and its position, then show it."""
        if camera_capture is None or camera_capture.cv2 is None:
            QMessageBox.warning(self, "Camera", "Camera support needs OpenCV (opencv-python-headless).")
            return
        if self.playback is not None:
            if self.camera_replay:
                self._show_camera_window()
            else:
                QMessageBox.information(self, "Camera", "This recording has no camera frames.")
            return
        cameras = camera_capture.list_cameras()
        dialog = CameraDialog(self.camera_cfg, self, cameras=cameras)
        if not cameras:
            dialog.preview_label.setText("No camera found. Plug in the USB camera and press Find cameras.")
        if dialog.exec_() != QDialog.Accepted:
            return
        self.camera_cfg = dialog.result_config()
        self.settings.setValue("camera", json.dumps(self.camera_cfg))
        self._start_camera()

    def _start_camera(self):
        if self.camera_worker is not None:
            self.camera_worker.stop()
            self.camera_worker = None
        if not self.camera_cfg.get("enabled") or self.camera_cfg.get("index") is None:
            self.camera_button.setText("CAMERA")
            return
        self.camera_worker = camera_capture.CameraWorker(int(self.camera_cfg["index"]))
        self.camera_worker.start()
        self.camera_button.setText("CAM ON")
        self._show_camera_window()

    def _camera_source(self):
        if self.camera_replay is not None and self.playback is not None:
            elapsed = time.monotonic() - self.playback['started']
            hit = camera_capture.nearest(self.camera_replay, elapsed)
            if hit is None:
                return None, "no camera frames"
            import cv2
            return cv2.imread(hit[1]), "replay  t=%.1f s  %s" % (elapsed, hit[1])
        worker = self.camera_worker
        if worker is None:
            return None, "camera off"
        frame, _ = worker.latest()
        text = "camera %s" % worker.index
        if worker.error:
            text += "  -  " + worker.error
        if worker.recording:
            text += "  -  REC %d frames" % worker.frames_recorded
        return frame, text

    def _show_camera_window(self):
        if self.camera_window is None:
            self.camera_window = CameraWindow(lambda: self.scene, self.camera_mount,
                                              self._camera_source)
        self.camera_window.show()
        self.camera_window.raise_()

    def _camera_for_recording(self):
        """Ask once, when the first recording starts and a camera is plugged
        in, whether to record it; returns True if the camera will record."""
        if camera_capture is None or camera_capture.cv2 is None:
            return False
        if not self.camera_cfg.get("asked") and self.camera_worker is None:
            cameras = camera_capture.list_cameras()
            if cameras:
                answer = QMessageBox.question(
                    self, "Camera",
                    "%d camera(s) found. Record the camera together with the radar?\n"
                    "You will be asked where the camera is mounted." % len(cameras))
                self.camera_cfg["asked"] = True
                self.settings.setValue("camera", json.dumps(self.camera_cfg))
                if answer == QMessageBox.Yes:
                    self.open_camera()
        return (self.camera_worker is not None and self.camera_worker.running
                and bool(self.camera_cfg.get("enabled")))

    def toggle_record(self, on):
        if on:
            camera = None
            if self._camera_for_recording():
                camera = {"index": self.camera_worker.index,
                          "mount": self.camera_cfg.get("mount", {}),
                          "record_fps": self.camera_worker.record_fps}
            path = self.recorder.start(settings=self.config.as_dict(), camera=camera)
            if camera:
                self.camera_worker.start_recording(self.recorder.camera_folder(), self.recorder.t0)
            self.record_button.setText("● REC 0")
            self.record_button.setToolTip(f"Recording to {path}"
                                          + (" with camera" if camera else "") + "; click to stop")
        else:
            cam_frames = None
            if self.camera_worker is not None and self.camera_worker.recording:
                self.camera_worker.stop_recording()
                cam_frames = self.camera_worker.frames_recorded
            path = self.recorder.stop()
            self.record_button.setText("RECORD")
            if path:
                cam = f", {cam_frames} camera frames" if cam_frames is not None else ""
                self.record_button.setToolTip(
                    f"Last recording: {path} ({self.recorder.frames} frames{cam}).\n"
                    f"Replay: ORDLAV.exe --play \"{path}\"\n"
                    f"Review with camera: tools/session_review.py \"{path}\"")

    def start_playback(self, path):
        """Replay a recording at the pace it was recorded."""
        header, frames = read_session(path)
        self.playback = {'frames': frames, 'index': 0, 'started': time.monotonic()}
        folder = session_camera_folder(path, header) if camera_capture is not None else None
        if folder:
            self.camera_replay = camera_capture.read_camera_index(folder)
            self.camera_replay_mount = camera_capture.CameraMount.from_dict(
                (header.get("camera") or {}).get("mount"))
            QTimer.singleShot(200, self._show_camera_window)
        self.connection_label.setText("REPLAY")
        self.connection_label.setProperty("state", "on")
        self._restyle(self.connection_label)
        self.ccvs_button.setEnabled(False)
        self.playback_timer = QTimer()
        self.playback_timer.timeout.connect(self._playback_tick)
        self.playback_timer.start(15)

    def _playback_tick(self):
        state = self.playback
        elapsed = time.monotonic() - state['started']
        frames = state['frames']
        while state['index'] < len(frames) and frames[state['index']][0] <= elapsed:
            self.update_with_json(frames[state['index']][1])
            state['index'] += 1
        if state['index'] >= len(frames):
            self.playback_timer.stop()
            self.connection_label.setText("REPLAY END")
            self.connection_label.setProperty("state", "off")
            self._restyle(self.connection_label)

    def reset_coverage(self):
        """RESET MAP: clean the entire map, e.g. after moving the radar.

        Clears the area covered, the furthest detection, point history, the
        current points / tracks / objects, the objects of interest and the
        panel scales. The next frame from the radar starts a fresh map."""
        self.scene.reset()
        self.plot_widget.update_data({})
        for panel in (self.doppler_panel, self.azimuth_panel):
            panel.reset_scale()
            panel.set_scene(self.scene)
        self.control_card.update_stats(self.scene.object_stats())
        self.object_table.update_objects(self.scene.objects, self.config)
        try:
            self.static_obj_table.update_data(['—'] * 2)
            self.dynamic_obj_table.update_data(['—'] * 4)
            self.counts_reported.update_data(['—'] * 2)
            self._update_object_card({})
            self._update_tables({})
        except Exception as e:
            print(f"Error resetting tables: {e}")
        self.plot_widget.update()

    def _apply_table_accents(self):
        self.static_alarm_table.set_accent(self.c('text_mid'))
        self.dynamic_alarm_table.set_accent(self.c('text_mid'))
        self.static_obj_table.set_accent(self.c('static_ooi'))
        self.dynamic_obj_table.set_accent(self.c('dynamic_ooi'))
        self.coverage_table.set_accent(self.c('coverage'))
        self.object_table.set_accent(self.c('text_bright'))
        for card in (self.class_table, self.stream_table, self.counts_reported):
            card.set_accent(self.c('text_bright'))

    # ── Layout ─────────────────────────────────────────────────────────────

    def setup_ui(self):
        self.setStyleSheet(build_style_sheet(self.theme))

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout()
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        central.setLayout(root)

        root.addWidget(self._build_header())

        controls = QWidget()
        controls_layout = QHBoxLayout()
        controls_layout.setContentsMargins(12, 10, 12, 0)
        controls.setLayout(controls_layout)
        self.control_card = ControlCard(self.config)
        self.control_card.changed.connect(self.on_config_changed)
        controls_layout.addWidget(self.control_card)
        root.addWidget(controls)

        body = QWidget()
        body_layout = QHBoxLayout()
        body_layout.setContentsMargins(12, 10, 12, 12)
        body_layout.setSpacing(12)
        body.setLayout(body_layout)
        root.addWidget(body, 1)

        # Range-Doppler and range-azimuth stacked to the left of the scene
        left = QWidget()
        left.setFixedWidth(340)
        left_layout = QVBoxLayout()
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(10)
        left.setLayout(left_layout)
        self.doppler_panel = ScatterPanel(
            "Range - Doppler", "radial velocity (m/s, closing < 0)", 'doppler',
            theme=self.theme)
        self.azimuth_panel = ScatterPanel(
            "Range - Azimuth", "azimuth (deg, right > 0)", 'azimuth',
            x_limit=90.0, theme=self.theme)
        left_layout.addWidget(self.doppler_panel, 1)
        left_layout.addWidget(self.azimuth_panel, 1)
        body_layout.addWidget(left)

        self.plot_widget = RadarPlotWidget(theme=self.theme)
        self.plot_widget.scene = self.scene
        self.plot_widget.zone_colours = self.zone_colours
        body_layout.addWidget(self.plot_widget, 1)
        body_layout.addWidget(self._build_side_panel())

    def _build_header(self):
        header = QWidget()
        header.setObjectName("header")
        header.setFixedHeight(62)
        layout = QHBoxLayout()
        layout.setContentsMargins(16, 0, 16, 0)
        layout.setSpacing(18)
        header.setLayout(layout)

        title = QLabel("ORION RADAR")
        title.setObjectName("appTitle")
        layout.addWidget(title)

        self.connection_label = QLabel("DISCONNECTED")
        self.connection_label.setObjectName("statusChip")
        self.connection_label.setProperty("state", "off")
        self.connection_label.setAlignment(Qt.AlignCenter)
        self.connection_label.setFixedHeight(26)
        layout.addWidget(self.connection_label, 0, Qt.AlignVCenter)

        layout.addStretch()

        # Ego speed sent to the radar as CCVS
        speed_caption = QLabel("SET EGO")
        speed_caption.setObjectName("caption")
        layout.addWidget(speed_caption)
        self.speed_input = QDoubleSpinBox()
        self.speed_input.setRange(0.0, MAX_SPEED_KMH)
        self.speed_input.setDecimals(1)
        self.speed_input.setSingleStep(5.0)
        self.speed_input.setSuffix(" km/h")
        self.speed_input.setFixedWidth(104)
        self.speed_input.setValue(float(self.settings.value("ego_kmh", 40.0)))
        self.speed_input.valueChanged.connect(self._speed_changed)
        layout.addWidget(self.speed_input)
        self.ccvs_button = QPushButton("SEND SPEED")
        self.ccvs_button.setObjectName("chip")
        self.ccvs_button.setCheckable(True)
        self.ccvs_button.setCursor(Qt.PointingHandCursor)
        self.ccvs_button.setFixedSize(112, 26)
        self.ccvs_button.setToolTip("Send this ego speed to the radar as J1939 CCVS")
        self.ccvs_button.toggled.connect(self.toggle_ccvs)
        layout.addWidget(self.ccvs_button)
        layout.addSpacing(10)

        self.record_button = QPushButton("RECORD")
        self.record_button.setObjectName("recordButton")
        self.record_button.setCheckable(True)
        self.record_button.setCursor(Qt.PointingHandCursor)
        self.record_button.setFixedSize(96, 26)
        self.record_button.setToolTip("Record every frame shown, for replay with --play")
        self.record_button.toggled.connect(self.toggle_record)
        layout.addWidget(self.record_button)

        self.camera_button = QPushButton("CAMERA")
        self.camera_button.setObjectName("themeToggle")
        self.camera_button.setCursor(Qt.PointingHandCursor)
        self.camera_button.setFixedSize(84, 26)
        self.camera_button.setToolTip("Find the USB camera, set where it sits relative to the "
                                      "radar, show it with the radar overlay and record it with RECORD")
        self.camera_button.clicked.connect(self.open_camera)
        layout.addWidget(self.camera_button)

        self.settings_button = QPushButton("SETTINGS")
        self.settings_button.setObjectName("themeToggle")
        self.settings_button.setCursor(Qt.PointingHandCursor)
        self.settings_button.setFixedSize(92, 26)
        self.settings_button.setToolTip("Ghost rules, zone sizes and zone colours")
        self.settings_button.clicked.connect(self.open_settings)
        layout.addWidget(self.settings_button)

        self.reset_button = QPushButton("RESET MAP")
        self.reset_button.setObjectName("themeToggle")
        self.reset_button.setCursor(Qt.PointingHandCursor)
        self.reset_button.setFixedSize(104, 26)
        self.reset_button.setToolTip("Clean the entire map: points, objects, area covered, history and panel scales")
        self.reset_button.clicked.connect(self.reset_coverage)
        layout.addWidget(self.reset_button)

        self.theme_button = QPushButton("LIGHT" if self.theme == 'dark' else "DARK")
        self.theme_button.setObjectName("themeToggle")
        self.theme_button.setCursor(Qt.PointingHandCursor)
        self.theme_button.setFixedSize(76, 26)
        self.theme_button.setToolTip("Switch between light and dark appearance")
        self.theme_button.clicked.connect(self.toggle_theme)
        layout.addWidget(self.theme_button)

        self.alarm_banner = QLabel("NO ALARM")
        self.alarm_banner.setObjectName("alarmBanner")
        self.alarm_banner.setProperty("level", "0")
        self.alarm_banner.setAlignment(Qt.AlignCenter)
        self.alarm_banner.setFixedSize(190, 34)
        layout.addWidget(self.alarm_banner, 0, Qt.AlignVCenter)

        speed_box = QWidget()
        speed_layout = QVBoxLayout()
        speed_layout.setContentsMargins(0, 0, 0, 0)
        speed_layout.setSpacing(0)
        speed_box.setLayout(speed_layout)

        self.ego_speed_label = QLabel("—")
        self.ego_speed_label.setObjectName("egoSpeed")
        self.ego_speed_label.setAlignment(Qt.AlignRight | Qt.AlignBottom)
        self.speed_caption = QLabel("EGO SPEED km/h")
        self.speed_caption.setObjectName("caption")
        self.speed_caption.setAlignment(Qt.AlignRight | Qt.AlignTop)
        speed_layout.addWidget(self.ego_speed_label)
        speed_layout.addWidget(self.speed_caption)
        layout.addWidget(speed_box)

        return header

    def _speed_changed(self, kmh):
        self.ccvs.set_speed_kmh(kmh)
        self.settings.setValue("ego_kmh", kmh)

    def _build_side_panel(self):
        panel = QWidget()
        panel.setObjectName("sidePanel")
        layout = QVBoxLayout()
        layout.setContentsMargins(0, 0, 6, 0)
        layout.setSpacing(10)
        panel.setLayout(layout)

        # The cards outgrow a laptop screen, so the panel scrolls
        scroll = QScrollArea()
        scroll.setObjectName("sideScroll")
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setFixedWidth(372)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFrameShape(QFrame.NoFrame)

        self.object_table = ObjectTableCard()
        layout.addWidget(self.object_table)

        self.class_table = DataTableWidget(
            "Moving / static", ["MOV PTS", "STA PTS", "MOV TRK", "STA TRK"])
        self.coverage_table = DataTableWidget(
            "Area covered", ["AZ FROM°", "AZ TO°", "RANGE m", "FURTHEST m"])
        self.coverage_table.setToolTip(
            "Outline holding all but the configured share of detections at each edge, "
            "and the furthest single detection that is not a ghost, since RESET MAP")
        self.static_obj_table = DataTableWidget(
            "Static object of interest", ["RANGE m", "LATERAL m"])
        self.dynamic_obj_table = DataTableWidget(
            "Moving object of interest", ["RANGE m", "LATERAL m", "Vx m/s", "Vy m/s"])
        self.static_alarm_table = DataTableWidget(
            "Static alarm thresholds", ["L1 m", "L2 m", "L3 m"])
        self.dynamic_alarm_table = DataTableWidget(
            "Moving alarm thresholds", ["L1 m", "L2 m", "L3 m"])
        self.counts_reported = DataTableWidget(
            "Objects reported by radar", ["DYNAMIC", "STATIC"])
        self.object_card = AttributeCard("Moving object of interest", [
            ("objId", "objId"),
            ("distX", "distX  (m)"),
            ("distY", "distY  (m)"),
            ("vrelX", "vrelX  (m/s)"),
            ("vrelY", "vrelY  (m/s)"),
            ("arelX", "arelX  (m/s²)"),
            ("arelY", "arelY  (m/s²)"),
            ("orientation", "orientation"),
            ("dynamic_property", "dynamic_property"),
            ("classification", "classification"),
            ("size", "length × width (m)"),
        ])
        # Unscaled LSB counts straight off the bus, so a suspect reading can
        # be checked against the DBC scaling without opening the log.
        self.raw_card = AttributeCard("Raw signal - moving object 1", [
            ("x_raw", "distX raw (LSB)"),
            ("x_check", "0.032 x raw - 60.8"),
            ("y_raw", "distY raw (LSB)"),
            ("y_check", "0.064 x raw - 131.072"),
            ("vx_raw", "vrelX raw (LSB)"),
            ("vy_raw", "vrelY raw (LSB)"),
            ("ttc", "time to collision (s)"),
            ("yaw", "yaw rate"),
        ])
        self.bus_card = AttributeCard("Bus health", [
            ("objects", "objects 1"),
            ("objects 2/3", "objects 2/3"),
            ("counts", "object counts"),
            ("alarm", "alarm + thresholds"),
            ("ttc", "time to collision"),
            ("ego speed", "ego speed"),
            ("ego yaw", "ego yaw"),
            ("HIL truth", "HIL ground truth"),
            ("radar stream", "radar TLV stream"),
        ])
        self.stream_table = DataTableWidget(
            "Stream", ["FRAMES", "FPS", "RADAR CYCLE"])

        for card in (self.class_table, self.coverage_table, self.counts_reported,
                     self.object_card, self.raw_card, self.dynamic_alarm_table,
                     self.bus_card, self.stream_table):
            layout.addWidget(card)

        self._apply_table_accents()

        layout.addStretch()

        self.timestamp_label = QLabel("—")
        self.timestamp_label.setObjectName("timestamp")
        self.timestamp_label.setAlignment(Qt.AlignLeft)
        layout.addWidget(self.timestamp_label)

        return scroll

    # ── Updates ────────────────────────────────────────────────────────────

    def format_value(self, value, decimal_places=1):
        try:
            if value in ('N/A', None, ''):
                return '—'
            return f"{float(value):.{decimal_places}f}"
        except (ValueError, TypeError):
            return str(value)

    def set_connected(self, connected):
        if connected == self._connected:
            return
        self._connected = connected
        self.connection_label.setText("LIVE" if connected else "DISCONNECTED")
        self.connection_label.setProperty("state", "on" if connected else "off")
        self._restyle(self.connection_label)

    def update_with_json(self, json_data):
        """Render one frame. No single missing message may abort the update."""
        try:
            self._frames_seen += 1
            self._frame_times.append(time.monotonic())

            if self.recorder.recording:
                self.recorder.add(json_data)
                if self.recorder.frames % 10 == 0:
                    self.record_button.setText(f"● REC {self.recorder.frames}")

            self.scene.update(json_data)
            self.plot_widget.update_data(json_data)
            for panel in (self.doppler_panel, self.azimuth_panel):
                panel.set_scene(self.scene)
            self.control_card.update_stats(self.scene.object_stats())
            self.object_table.update_objects(self.scene.objects, self.config)
            self._update_ego_speed(json_data)
            self._update_alarm(json_data)
            self._update_tables(json_data)
        except Exception as e:
            print(f"Error updating display: {e}")

    def _update_ego_speed(self, json_data):
        if self.scene is not None and self.scene.ego_known:
            self.ego_speed_label.setText(f"{self.scene.ego_mps * 3.6:.1f}")
            self.speed_caption.setText(f"EGO SPEED km/h · {self.scene.ego_source}")
            return
        try:
            # The signal is m/s (DBC Vehicle_Data_Speed); shown as km/h
            speed_mps = float((json_data.get('ego_speed') or {}).get('ego_speed'))
        except (TypeError, ValueError, AttributeError):
            return  # keep the last known speed rather than blanking it
        if speed_mps >= 0:
            self.ego_speed_label.setText(f"{speed_mps * 3.6:.1f}")
            source = (json_data.get('ego_speed') or {}).get('source')
            self.speed_caption.setText(
                f"EGO SPEED km/h · {source}" if source else "EGO SPEED km/h")

    def _update_alarm(self, json_data):
        status = json_data.get('Alarm_status') or {}
        alarm_type = status.get('Alarm_type')

        if alarm_type:
            self._frames_without_alarm = 0
            level = max(1, min(3, int(alarm_type)))
            self.alarm_banner.setText(f"ALARM  LEVEL {level}")
            self.alarm_banner.setProperty("level", str(level))
        else:
            self._frames_without_alarm += 1
            if self._frames_without_alarm >= self.ALARM_CLEAR_FRAMES:
                self.alarm_banner.setText("NO ALARM")
                self.alarm_banner.setProperty("level", "0")
        self._restyle(self.alarm_banner)

    def _update_tables(self, json_data):
        counts = self.scene.counts()
        self.class_table.update_data([
            counts['moving_points'], counts['static_points'],
            counts['moving_tracks'], counts['static_tracks']])
        self._update_coverage_card()

        static_obj = json_data.get('Static_obj') or {}
        if static_obj:
            self.static_obj_table.update_data([
                self.format_value(static_obj.get('x_val')),
                self.format_value(static_obj.get('y_val')),
            ])

        dynamic_obj = json_data.get('Dynamic_obj') or {}
        if dynamic_obj:
            self.dynamic_obj_table.update_data([
                self.format_value(dynamic_obj.get('x_val')),
                self.format_value(dynamic_obj.get('y_val')),
                self.format_value(dynamic_obj.get('Vx_val')),
                self.format_value(dynamic_obj.get('Vy_val')),
            ])

        now = time.monotonic()
        for key, card_key in (('Dynamic_obj', 'dynamic'),
                              ('Static_obj', 'static'),
                              ('Alarm_thresh', 'thresholds')):
            if json_data.get(key):
                self._last_seen[card_key] = now

        counts = json_data.get('Object_counts') or {}
        if counts:
            self.counts_reported.update_data([
                counts.get('dynamic', '—'), counts.get('static', '—')])

        self._update_object_card(json_data.get('Dynamic_obj') or {})
        self._update_raw_card(json_data)
        self._update_bus_card(json_data.get('Bus') or {})

        thresholds = json_data.get('Alarm_thresh') or {}
        if thresholds:
            # An all-zero set means the unit has no thresholds programmed;
            # showing "0 0 0" reads as real data and hides that.
            levels = [thresholds.get(k) for k in
                      ('Level_1_Sta', 'Level_2_Sta', 'Level_3_Sta',
                       'Level_1_Mov', 'Level_2_Mov', 'Level_3_Mov')]
            if not any(levels):
                self.static_alarm_table.update_data(['not set'] * 3)
                self.dynamic_alarm_table.update_data(['not set'] * 3)
                return

            self.static_alarm_table.update_data([
                self.format_value(thresholds.get('Level_1_Sta'), 0),
                self.format_value(thresholds.get('Level_2_Sta'), 0),
                self.format_value(thresholds.get('Level_3_Sta'), 0),
            ])
            self.dynamic_alarm_table.update_data([
                self.format_value(thresholds.get('Level_1_Mov'), 0),
                self.format_value(thresholds.get('Level_2_Mov'), 0),
                self.format_value(thresholds.get('Level_3_Mov'), 0),
            ])

    def _update_object_card(self, payload):
        """Fill the attribute block, marking derived values as derived."""
        if not payload:
            return
        plot = self.plot_widget
        try:
            dist_x = float(payload.get('x_val'))
            dist_y = float(payload.get('y_val'))
            vrel_x = float(payload.get('Vx_val'))
            vrel_y = float(payload.get('Vy_val'))
        except (TypeError, ValueError):
            return

        heading, basis = plot.object_heading(vrel_x, vrel_y)
        if heading is None:
            orientation = "—"
        else:
            suffix = "derived" if basis == "abs" else "derived, rel"
            orientation = f"{math.degrees(heading):+.0f}°  ({suffix})"

        length, width = plot.object_footprint(dist_y, dist_x)
        from_cluster = any(
            abs(float(c.get('C_X', 0)) - dist_y) < 3.0
            and abs(float(c.get('C_Y', 0)) - dist_x) < 3.0
            for c in plot.clusters)

        at_floor = dist_x <= plot.SENSOR_MIN_RANGE_M
        self.object_card.update_values({
            # Not transmitted by the radar - see the DBC; left blank on purpose
            "objId": None,
            "distX": (f"{dist_x:.2f}  (at sensor minimum)" if at_floor
                      else f"{dist_x:.2f}"),
            "distY": f"{dist_y:.2f}",
            "vrelX": f"{vrel_x:.2f}",
            "vrelY": f"{vrel_y:.2f}",
            "arelX": None,
            "arelY": None,
            "orientation": orientation,
            "dynamic_property": plot.dynamic_property(vrel_x, vrel_y) + " (derived)",
            "classification": None,
            "size": (f"{length:.1f} × {width:.1f}  (cluster)" if from_cluster
                     else f"{length:.1f} × {width:.1f}  (default)"),
        })

    def _update_raw_card(self, json_data):
        """Unscaled counts plus the DBC arithmetic applied to them."""
        payload = json_data.get('Dynamic_obj') or {}
        timing = json_data.get('Time_msg') or {}
        vehicle = json_data.get('Vehicle') or {}

        x_raw = payload.get('x_raw')
        y_raw = payload.get('y_raw')
        values = {
            "x_raw": x_raw,
            "x_check": f"{0.032 * x_raw - 60.8:.3f} m" if x_raw is not None else None,
            "y_raw": y_raw,
            "y_check": f"{0.064 * y_raw - 131.072:.3f} m" if y_raw is not None else None,
            "vx_raw": payload.get('vx_raw'),
            "vy_raw": payload.get('vy_raw'),
            "ttc": timing.get('ttc'),
            "yaw": vehicle.get('yaw_rate'),
        }
        self.raw_card.update_values(values)
        cycle = (json_data.get('Object_counts') or {}).get('dynamic_cycle')
        self._radar_cycle = cycle
        if cycle:
            self._cycle_ever_nonzero = True

    def _update_bus_card(self, bus):
        """Which expected messages are arriving. A group that is never seen is
        a missing feature, not a momentary gap."""
        if not bus:
            return
        values = {}
        for name, entry in bus.items():
            state = entry.get("state")
            if state == "never":
                values[name] = "not sent"
            elif state == "silent":
                values[name] = f"silent {entry.get('age', 0):.0f}s"
            else:
                values[name] = f"{entry.get('hz', 0):.1f} Hz"
        self.bus_card.update_values(values)

    # How long a panel may go without an update before it is called stale.
    STALE_AFTER_S = 1.5

    def _refresh_staleness(self):
        """Age out panels whose message has stopped arriving."""
        now = time.monotonic()
        for key, card in (('dynamic', self.object_card),
                          ('static', self.static_obj_table),
                          ('thresholds', self.dynamic_alarm_table)):
            last = self._last_seen.get(key)
            if last is None:
                continue
            age = now - last
            card.set_stale(age > self.STALE_AFTER_S, age)

    def refresh_status(self):
        """Clock, frame counter and measured frame rate."""
        now = datetime.datetime.now()
        self.timestamp_label.setText(now.strftime("%Y-%m-%d  %H:%M:%S"))

        fps = 0.0
        if len(self._frame_times) >= 2:
            span = self._frame_times[-1] - self._frame_times[0]
            if span > 0:
                fps = (len(self._frame_times) - 1) / span
        self._refresh_staleness()

        # A counter stuck at zero is not implemented on this unit, which is
        # worth distinguishing from one that is genuinely counting.
        cycle = getattr(self, '_radar_cycle', None)
        if cycle in (None, ''):
            cycle_text = "—"
        elif not getattr(self, '_cycle_ever_nonzero', False):
            cycle_text = "not sent"
        else:
            cycle_text = f"{int(cycle):,}"
        self.stream_table.update_data([
            f"{self._frames_seen:,}", f"{fps:.1f}", cycle_text])

    @staticmethod
    def _restyle(widget):
        widget.style().unpolish(widget)
        widget.style().polish(widget)

    def closeEvent(self, event):
        if getattr(self, 'socket_thread', None) is not None:
            self.socket_thread.stop()
        if hasattr(self, 'status_timer'):
            self.status_timer.stop()
        # Never leave CCVS running after the window that controls it is gone
        self.ccvs.stop()
        if self.camera_worker is not None:
            self.camera_worker.stop()
        if self.camera_window is not None:
            self.camera_window.close()
        self.recorder.stop()
        event.accept()


def build_style_sheet(theme):
    """Qt style sheet for the chrome around the radar scene."""
    t = THEMES[theme]
    return f"""
QMainWindow, QWidget {{ background-color: {t['bg_deep']}; color: {t['text_bright']};
                        font-family: "Helvetica Neue", Arial, sans-serif; }}
#header {{ background-color: {t['header_bg']}; border-bottom: 1px solid {t['panel_border']}; }}
#appTitle {{ font-size: 17px; font-weight: 700; letter-spacing: 2px;
             color: {t['text_bright']}; }}
#caption {{ font-size: 9px; letter-spacing: 1.4px; color: {t['text_dim']}; }}
#egoSpeed {{ font-size: 27px; font-weight: 700; color: {t['text_bright']}; }}
#timestamp {{ font-size: 10px; color: {t['text_dim']}; padding: 2px 2px 6px 2px; }}

#statusChip {{ font-size: 10px; font-weight: 700; letter-spacing: 1.2px;
               padding: 4px 10px; border-radius: 9px; }}
#statusChip[state="on"]  {{ color: {t['alarm_1']};
                            background-color: {rgba(theme, 'alarm_1', 0.12)};
                            border: 1px solid {rgba(theme, 'alarm_1', 0.45)}; }}
#statusChip[state="off"] {{ color: {t['text_dim']};
                            background-color: {rgba(theme, 'text_dim', 0.10)};
                            border: 1px solid {rgba(theme, 'text_dim', 0.35)}; }}

#themeToggle {{ font-size: 10px; font-weight: 700; letter-spacing: 1.2px;
                color: {t['text_mid']}; background-color: {rgba(theme, 'text_dim', 0.10)};
                border: 1px solid {t['panel_border']}; border-radius: 13px; }}
#themeToggle:hover {{ color: {t['text_bright']};
                      background-color: {rgba(theme, 'text_dim', 0.20)}; }}

#alarmBanner {{ font-size: 12px; font-weight: 700; letter-spacing: 1.4px;
                padding: 7px 0; border-radius: 6px; }}
#alarmBanner[level="0"] {{ color: {t['text_dim']};
                           background-color: {rgba(theme, 'text_dim', 0.10)};
                           border: 1px solid {rgba(theme, 'text_dim', 0.30)}; }}
#alarmBanner[level="1"] {{ color: {t['alarm_1']};
                           background-color: {rgba(theme, 'alarm_1', 0.14)};
                           border: 1px solid {rgba(theme, 'alarm_1', 0.55)}; }}
#alarmBanner[level="2"] {{ color: {t['alarm_2']};
                           background-color: {rgba(theme, 'alarm_2', 0.16)};
                           border: 1px solid {rgba(theme, 'alarm_2', 0.60)}; }}
#alarmBanner[level="3"] {{ color: {t['alarm_3']};
                           background-color: {rgba(theme, 'alarm_3', 0.20)};
                           border: 1px solid {rgba(theme, 'alarm_3', 0.75)}; }}

#chip {{ font-size: 10px; font-weight: 700; letter-spacing: 1px; padding: 0 10px;
          color: {t['text_dim']}; background-color: transparent;
          border: 1px solid {t['panel_border']}; border-radius: 13px; }}
#chip:hover {{ color: {t['text_bright']}; }}
#chip:checked {{ color: {t['text_bright']}; background-color: {rgba(theme, 'track', 0.18)};
                  border: 1px solid {rgba(theme, 'track', 0.65)}; }}
#chip:disabled {{ color: {t['grid_major']}; }}
#recordButton {{ font-size: 10px; font-weight: 700; letter-spacing: 1.2px;
                 color: {t['text_mid']}; background-color: {rgba(theme, 'text_dim', 0.10)};
                 border: 1px solid {t['panel_border']}; border-radius: 13px; }}
#recordButton:checked {{ color: #FFFFFF; background-color: {t['alarm_3']};
                         border: 1px solid {t['alarm_3']}; }}
#statValue {{ font-size: 17px; font-weight: 700; color: {t['text_bright']}; }}
QSpinBox, QDoubleSpinBox {{ background-color: {t['panel_bg']}; color: {t['text_bright']};
                            border: 1px solid {t['panel_border']}; border-radius: 4px;
                            padding: 2px 4px; font-size: 12px; min-height: 20px; }}
#objectTable {{ font-size: 11px; font-weight: 600; }}
#sideScroll {{ background-color: transparent; }}
QDialog QGroupBox {{ font-weight: 700; border: 1px solid {t['panel_border']};
                     border-radius: 6px; margin-top: 10px; padding: 10px 8px 6px 8px; }}
QDialog QGroupBox::title {{ subcontrol-origin: margin; left: 8px; padding: 0 4px; }}
QCheckBox {{ color: {t['text_bright']}; }}

#sidePanel {{ background-color: transparent; }}
#card {{ background-color: {t['panel_bg']}; border: 1px solid {t['panel_border']};
         border-radius: 8px; }}
#cardTitle {{ font-size: 9px; font-weight: 700; letter-spacing: 1.3px;
              color: {t['text_dim']}; padding: 8px 12px 2px 12px; }}

QTableWidget {{ background-color: transparent; border: none;
                color: {t['text_bright']}; font-size: 15px; font-weight: 600; }}
QTableWidget::item {{ padding: 2px; border: none; }}
QHeaderView::section {{ background-color: transparent; color: {t['text_dim']};
                        border: none; font-size: 9px; font-weight: 700;
                        letter-spacing: 0.8px; padding: 0 0 2px 0; }}
#attrName {{ font-size: 11px; color: {t['text_dim']}; }}
#attrValue {{ font-size: 12px; font-weight: 600; color: {t['text_bright']}; }}
#attrValue[missing="yes"] {{ color: {t['text_dim']}; font-weight: 400; }}
#attrValue[stale="yes"] {{ color: {t['text_dim']}; font-weight: 400; }}
#cardTitle[stale="yes"] {{ color: {t['alarm_2']}; }}
QToolTip {{ background-color: {t['panel_bg']}; color: {t['text_bright']};
            border: 1px solid {t['panel_border']}; padding: 4px; }}
QScrollBar:vertical, QScrollBar:horizontal {{ width: 0px; height: 0px; }}
"""


class RadarDataInterface:
    """Interface for receiving JSON data from external sources."""

    def __init__(self, visualizer):
        self.visualizer = visualizer

    def process_frame_data(self, json_data):
        if isinstance(json_data, str):
            json_data = json.loads(json_data)
        self.visualizer.update_with_json(json_data)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Live radar visualizer for the Orion CAN frame processor.")
    parser.add_argument("--theme", choices=sorted(THEMES), default=None,
                        help="Start in this appearance (default: last used)")
    parser.add_argument("--play", metavar="SESSION.jsonl", default=None,
                        help="Replay a recording instead of connecting to the processor")
    parser.add_argument("--can-source", default="kvaser",
                        help="CAN interface used to send ego speed (default: kvaser)")
    parser.add_argument("--can-channel", default="0",
                        help="CAN channel used to send ego speed (default: 0)")
    parser.add_argument("--record-dir", default="recordings",
                        help="Where RECORD saves sessions (default: ./recordings)")
    return parser.parse_known_args(argv)[0]


def main():
    args = parse_args(sys.argv[1:])

    app = QApplication(sys.argv)
    app.setStyle('Fusion')

    main_window = RadarVisualizerMainWindow(
        theme=args.theme, play=args.play, can_source=args.can_source,
        can_channel=args.can_channel, record_dir=args.record_dir)
    main_window.show()

    app.radar_interface = RadarDataInterface(main_window)
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
