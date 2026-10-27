"""Top-down sonar return view with explicit acoustic-width limitations.

Only raw return points and supported foreground segments are drawn. A precise
box outline is never inferred from thirteen acoustic ranges. This widget is
advisory and does not modify firmware navigation/clearance validity.
"""
import math

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import (QCheckBox, QComboBox, QHBoxLayout, QLabel,
                              QSizePolicy, QVBoxLayout, QWidget)

from sonar_profile import ANGLES, MAX_PROFILE_AGE_MS, analyze_profile

SCAN_RESULTS = ("IDLE", "QUEUED", "SCANNING", "COMPLETE", "PARTIAL", "NO RETURNS", "DISABLED", "ABORTED")
GROUP_COLORS = ("#087f8c", "#cf7b12", "#7b61a8", "#328052", "#b6506b")


class _ReturnCanvas(QWidget):
    def __init__(self, owner):
        super().__init__(owner)
        self.owner = owner
        self.setMinimumSize(320, 235)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMouseTracking(True)
        self._hits = []

    def _geometry(self):
        area = QRectF(48, 27, max(1, self.width() - 68), max(1, self.height() - 100))
        extent = self.owner.view_range_cm()
        scale = area.height() / extent
        origin = QPointF(area.center().x(), area.bottom())
        return area, extent, scale, origin, area.width() / (2 * scale)

    def _project(self, right, forward, scale, origin):
        return QPointF(origin.x() + right * scale, origin.y() - forward * scale)

    def paintEvent(self, event):
        del event
        owner = self.owner
        analysis = owner.analysis
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor("#f6f9fc"))
        area, extent, scale, origin, lateral_extent = self._geometry()
        self._hits = []
        step = 10 if extent <= 75 else 25 if extent <= 150 else 50 if extent <= 300 else 100
        grid_left = area.left()
        grid_right = area.right()
        grid_top = origin.y() - extent * scale
        for centimetres in range(0, int(extent) + 1, step):
            y = origin.y() - centimetres * scale
            painter.setPen(QPen(QColor("#dce5ee"), 1))
            painter.drawLine(QPointF(grid_left, y), QPointF(grid_right, y))
            painter.setPen(QColor("#62778b"))
            painter.drawText(QRectF(1, y - 8, max(1, grid_left - 7), 16),
                             Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, str(centimetres))
        lateral_ticks = int(lateral_extent // step)
        for centimetres in range(-lateral_ticks * step, lateral_ticks * step + 1, step):
            x = origin.x() + centimetres * scale
            painter.setPen(QPen(QColor("#dce5ee"), 1))
            painter.drawLine(QPointF(x, origin.y()), QPointF(x, grid_top))
            if centimetres % (2 * step) == 0 or extent <= 75:
                painter.setPen(QColor("#62778b"))
                painter.drawText(QRectF(x - 17, origin.y() + 5, 34, 17),
                                 Qt.AlignmentFlag.AlignCenter, str(centimetres))
        painter.setPen(QPen(QColor("#8ba2b9"), 1, Qt.PenStyle.DashLine))
        painter.drawLine(origin, QPointF(origin.x(), grid_top))
        painter.setPen(QColor("#334e68"))
        painter.drawText(8, 17, "Forward (cm)")
        painter.drawText(QRectF(0, self.height() - 21, self.width(), 18),
                         Qt.AlignmentFlag.AlignCenter, "Left  ←    Lateral distance (cm)    →  Right")

        # Show the scan aperture as context, not as observed object boundaries.
        painter.save()
        painter.setClipRect(area)
        painter.setPen(QPen(QColor("#d3dee9"), 1, Qt.PenStyle.DashLine))
        for degrees in (30, 150):
            r = math.radians(degrees)
            painter.drawLine(origin, self._project(extent * math.cos(r), extent * math.sin(r), scale, origin))
        scanning = bool(owner.data.get("diagnostic_scan") or owner.data.get("scan_status") in (1, 2))
        if scanning and owner.fresh:
            degrees = owner.data.get("scan_angle_deg", 90)
            if isinstance(degrees, (int, float)) and 0 <= degrees <= 180:
                r = math.radians(degrees)
                painter.setPen(QPen(QColor("#5082bc"), 2, Qt.PenStyle.DashLine))
                painter.drawLine(origin, self._project(extent * math.cos(r), extent * math.sin(r), scale, origin))

        clipped = 0
        for group_index, group in enumerate(analysis.groups):
            selected = group_index == analysis.foreground_index
            background = (analysis.foreground is not None and
                          group.depth_cm > analysis.foreground.depth_cm + max(8, .2 * analysis.foreground.depth_cm))
            color = QColor("#087f8c" if selected else "#93a7b9" if background else
                           GROUP_COLORS[(group_index + 1) % len(GROUP_COLORS)])
            if not analysis.current:
                color = QColor("#a7b2be")
            previous = None
            for point in group.points:
                if abs(point.right_cm) > lateral_extent or point.forward_cm > extent:
                    clipped += 1
                    previous = None
                    continue
                xy = self._project(point.right_cm, point.forward_cm, scale, origin)
                if owner.rays_check.isChecked():
                    ray_color = QColor(color)
                    ray_color.setAlpha(65)
                    painter.setPen(QPen(ray_color, 1))
                    painter.drawLine(origin, xy)
                if previous is not None and analysis.current:
                    painter.setPen(QPen(color, 3 if selected else 1.5))
                    painter.drawLine(previous, xy)
                painter.setPen(QPen(QColor("#ffffff"), 1))
                painter.setBrush(color)
                painter.drawEllipse(xy, 5 if selected else 4, 5 if selected else 4)
                self._hits.append((xy, point, group_index))
                previous = xy

        if analysis.width_available and analysis.foreground:
            group = analysis.foreground
            left = min(group.points, key=lambda p: p.right_cm)
            right = max(group.points, key=lambda p: p.right_cm)
            dimension_y = min(extent * .91, max(p.forward_cm for p in group.points) + max(6, extent * .09))
            if (max(abs(left.right_cm), abs(right.right_cm)) <= lateral_extent and
                    max(p.forward_cm for p in group.points) <= extent):
                a = self._project(left.right_cm, dimension_y, scale, origin)
                b = self._project(right.right_cm, dimension_y, scale, origin)
                painter.setPen(QPen(QColor("#116c58"), 1.5))
                painter.drawLine(a, b)
                for edge, endpoint in ((a, left), (b, right)):
                    painter.drawLine(QPointF(edge.x(), edge.y() - 5), QPointF(edge.x(), edge.y() + 5))
                    painter.setPen(QPen(QColor("#5c9f8d"), 1, Qt.PenStyle.DashLine))
                    painter.drawLine(edge, self._project(endpoint.right_cm, endpoint.forward_cm, scale, origin))
                    painter.setPen(QPen(QColor("#116c58"), 1.5))
                label = f"Acoustic span ≈ {analysis.acoustic_span_cm:.0f} cm"
                width = painter.fontMetrics().horizontalAdvance(label) + 14
                label_rect = QRectF((a.x() + b.x() - width) / 2, a.y() - 23, width, 19)
                painter.fillRect(label_rect, QColor("#e4f4ee"))
                painter.setPen(QColor("#116c58"))
                painter.drawText(label_rect, Qt.AlignmentFlag.AlignCenter, label)

        # The origin icon is symbolic; its drawn dimensions are not a measured footprint.
        painter.restore()
        painter.setPen(QPen(QColor("#244f7d"), 1.5))
        painter.setBrush(QColor("#d8e7f5"))
        painter.drawPolygon(QPolygonF((QPointF(origin.x(), origin.y() - 12),
                                      QPointF(origin.x() - 7, origin.y() + 1),
                                      QPointF(origin.x() + 7, origin.y() + 1))))
        painter.setPen(QColor("#244f7d"))
        painter.drawText(QRectF(origin.x() - 54, origin.y() + 23, 108, 16),
                         Qt.AlignmentFlag.AlignCenter, "Sensor / robot")
        if clipped:
            painter.setPen(QColor("#7a6542"))
            painter.drawText(QRectF(80, 3, max(1, self.width() - 87), 20),
                             Qt.AlignmentFlag.AlignRight, f"{clipped} returns outside view · zoom out")
        if not analysis.current:
            painter.setPen(QColor("#8a6267"))
            painter.drawText(QRectF(grid_left, grid_top + 5, area.width(), 20),
                             Qt.AlignmentFlag.AlignCenter, "No current completed profile")

    def mouseMoveEvent(self, event):
        position = event.position()
        for xy, point, group_index in self._hits:
            if math.hypot(position.x() - xy.x(), position.y() - xy.y()) <= 10:
                self.setToolTip(f"Return {point.index + 1}/13 · group {group_index + 1}\n"
                                f"Angle {point.angle_deg}° · slant range {point.range_cm:g} cm\n"
                                f"Right {point.right_cm:.1f} cm · forward {point.forward_cm:.1f} cm\n"
                                "Acoustic reflection, not a verified physical edge")
                return
        self.setToolTip("Top-down ultrasonic returns. Hover a point for angle, slant range and projected position.")


class ObstacleView(QWidget):
    """Drop-in desktop view. Rich updates use set_profile(snapshot, fresh)."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(360, 360)
        self.data = {}
        self.fresh = False
        self.distances = []
        self.analysis = analyze_profile([], current=False, ready=False)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)
        controls = QHBoxLayout()
        title = QLabel("Top-down acoustic returns")
        title.setStyleSheet("font-weight: bold; color: #25445f")
        controls.addWidget(title)
        controls.addStretch()
        self.scale_combo = QComboBox()
        for label, value in (("Auto focus", "focus"), ("Fit all", "all"),
                             ("50 cm", 50), ("100 cm", 100), ("200 cm", 200), ("400 cm", 400)):
            self.scale_combo.addItem(label, value)
        self.scale_combo.currentIndexChanged.connect(self._refresh_canvas)
        controls.addWidget(self.scale_combo)
        self.rays_check = QCheckBox("Rays")
        self.rays_check.toggled.connect(self._refresh_canvas)
        controls.addWidget(self.rays_check)
        layout.addLayout(controls)
        self.status = QLabel("No completed scan")
        self.status.setWordWrap(True)
        self.status.setStyleSheet("color: #526e87")
        layout.addWidget(self.status)
        self.canvas = _ReturnCanvas(self)
        layout.addWidget(self.canvas, 1)
        self.summary = QLabel("Width unresolved")
        self.summary.setWordWrap(True)
        self.summary.setStyleSheet("font-weight: bold; color: #1b635b")
        layout.addWidget(self.summary)
        self.details = QLabel()
        self.details.setWordWrap(True)
        self.details.setStyleSheet("color: #675a43")
        layout.addWidget(self.details)
        self.limit = QLabel("Teal: nearest group · gray: farther returns · other colours: other groups.\n"
                            "Lines join adjacent echoes. Acoustic span is not calibrated physical width.")
        self.limit.setWordWrap(True)
        self.limit.setStyleSheet("color: #60758a; font-size: 11px")
        layout.addWidget(self.limit)

    @property
    def valid(self):
        return self.analysis.current and bool(self.analysis.points)

    def _refresh_canvas(self, *args):
        del args
        self.canvas.update()

    def set_scan(self, distances, valid):
        """Compatibility with the old plot API and archived desktop tests."""
        self.set_profile(dict(scan_distances_cm=list(distances or []), profile_ready=int(bool(valid)),
                              profile_age_ms=0, scan_status=4 if valid else 0,
                              ultrasonic_enabled=1), bool(valid))

    def set_profile(self, data, fresh):
        self.data = dict(data or {})
        self.fresh = bool(fresh)
        self.distances = list(self.data.get("scan_distances_cm") or [])
        scanning = bool(self.data.get("diagnostic_scan") or self.data.get("scan_status") in (1, 2))
        self.analysis = analyze_profile(self.distances, current=self.fresh,
            age_ms=self.data.get("profile_age_ms", 65535), ready=bool(self.data.get("profile_ready")),
            scanning=scanning, hardware_enabled=bool(self.data.get("ultrasonic_enabled", True)))
        result = self.data.get("scan_status", 0)
        result_label = SCAN_RESULTS[result] if isinstance(result, int) and 0 <= result < len(SCAN_RESULTS) else "UNKNOWN"
        count = self.data.get("scan_valid_rays", len(self.analysis.points))
        age = self.data.get("profile_age_ms", 65535)
        age_label = f"{age / 1000:.1f} s" if isinstance(age, (int, float)) and age < 65535 else "unknown"
        current_label = "current" if self.analysis.current else "not current"
        self.status.setText(f"{result_label} · {count}/13 valid angle samples · profile age {age_label} · {current_label}")
        if self.analysis.width_available:
            lower, upper = self.analysis.sampling_span_interval_cm
            self.summary.setText(f"Estimated acoustic span ≈ {self.analysis.acoustic_span_cm:.0f} cm · uncalibrated")
            right_edge, left_edge = self.analysis.edge_angle_intervals
            bracket = (f"Edge angles: right {right_edge[0]}–{right_edge[1]}°, left {left_edge[0]}–{left_edge[1]}°. "
                       f"Sampling bracket ≈ {lower:.0f}–{upper:.0f} cm (local flat-face assumption; beam error excluded).")
            firmware_note = (" Firmware still reports unresolved edges; this view is advisory."
                             if self.data.get("apparent_width_available") == 0 else "")
            self.details.setText(self.analysis.reason + " " + bracket + firmware_note)
            self.details.setToolTip(self.analysis.suggestion)
        else:
            self.summary.setText("Width unresolved · " + self.analysis.reason)
            self.details.setText(self.analysis.suggestion)
            self.details.setToolTip(self.analysis.reason)
        self.status.setToolTip(self.analysis.confidence)
        self.canvas.update()

    def view_range_cm(self):
        mode = self.scale_combo.currentData()
        if isinstance(mode, int):
            return mode
        points = self.analysis.points
        # Keep centimetres isotropic while fitting the current viewport aspect.
        # The scale choice denotes forward range; lateral limits follow the view.
        aspect = 2 * max(1, self.canvas.height() - 100) / max(1, self.canvas.width() - 68)
        if mode == "focus" and self.analysis.foreground:
            group = self.analysis.foreground
            extent = max(30, max(abs(p.right_cm) for p in group.points) * aspect * 1.35,
                         max(p.forward_cm for p in group.points) * 1.55)
        else:
            extent = max((max(abs(p.right_cm) * aspect, p.forward_cm) * 1.12 for p in points), default=100)
        return max(50, min(1200, math.ceil(extent / 25) * 25))


ScanPlot = ObstacleView
