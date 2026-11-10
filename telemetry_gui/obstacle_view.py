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

from sonar_profile import ANGLES, MAX_PROFILE_AGE_MS, analyze_profile, analyze_targeted_profile, analyze_detailed_profile, coarse_scan, edge_follow_up, fine_points, scan_point_label
from scan_geometry import analyze_geometry

SCAN_RESULTS = ("IDLE", "QUEUED", "SCANNING", "COMPLETE", "PARTIAL", "NO RETURNS", "DISABLED", "ABORTED")
GROUP_COLORS = ("#087f8c", "#cf7b12", "#7b61a8", "#328052", "#b6506b")


class _ReturnCanvas(QWidget):
    def __init__(self, owner):
        super().__init__(owner)
        self.owner = owner
        self.setMinimumSize(280, 150)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMouseTracking(True)
        self._hits = []
        self._annotation_rects = []
        self._dimension_labels = []

    def _annotate(self, painter, area, requests, occupied):
        """Place useful labels without obscuring points or other labels.

        Full range labels are intentionally omitted when a narrow/short view
        cannot fit them. Every point retains its ID/angle/range hover readout.
        """
        self._annotation_rects = []
        hidden = 0
        metrics = painter.fontMetrics()
        for anchor, label, color in requests:
            width = metrics.horizontalAdvance(label) + 10
            height = metrics.height() + 4
            if width > area.width() - 6 or height > area.height() - 6:
                hidden += 1
                continue
            placed = None
            # Try short leader lines first; fan dense returns into spare rows.
            for dx, dy in ((0, -24), (0, 25), (40, -24), (-40, -24),
                           (40, 25), (-40, 25), (0, -48), (0, 49),
                           (70, -48), (-70, -48), (70, 49), (-70, 49),
                           (0, -72), (0, 73)):
                rect = QRectF(anchor.x() + dx - width / 2,
                              anchor.y() + dy - height / 2, width, height)
                rect.moveLeft(max(area.left() + 3, min(rect.left(), area.right() - width - 3)))
                rect.moveTop(max(area.top() + 3, min(rect.top(), area.bottom() - height - 3)))
                if not any(rect.adjusted(-3, -2, 3, 2).intersects(other) for other in occupied):
                    placed = rect
                    break
            if placed is None:
                hidden += 1
                continue
            occupied.append(placed)
            self._annotation_rects.append(placed)
            painter.setPen(QPen(QColor(color), .8))
            painter.drawLine(anchor, placed.center())
            painter.setBrush(QColor("#fbfdff"))
            painter.drawRoundedRect(placed, 3, 3)
            painter.setPen(QColor(color))
            painter.drawText(placed, Qt.AlignmentFlag.AlignCenter, label)
        return hidden

    def _dimension(self, painter, area, scale, origin, first_x, last_x,
                   forward, label, color, dashed=False, occupied=()):
        a = self._project(first_x, forward, scale, origin)
        b = self._project(last_x, forward, scale, origin)
        if not (area.contains(a) and area.contains(b)):
            return None
        pen = QPen(QColor(color), 1.5, Qt.PenStyle.DashLine if dashed else Qt.PenStyle.SolidLine)
        painter.setPen(pen)
        painter.drawLine(a, b)
        for edge in (a, b):
            painter.drawLine(QPointF(edge.x(), edge.y() - 4), QPointF(edge.x(), edge.y() + 4))
        # The inward arrowheads are dimension marks, not claimed surface edges.
        for edge, direction in ((a, 1), (b, -1)):
            painter.drawLine(edge, QPointF(edge.x() + direction * 5, edge.y() - 3))
            painter.drawLine(edge, QPointF(edge.x() + direction * 5, edge.y() + 3))
        width = painter.fontMetrics().horizontalAdvance(label) + 12
        if width > area.width() - 6:
            return None
        rect = QRectF((a.x() + b.x() - width) / 2, a.y() - painter.fontMetrics().height() - 6,
                      width, painter.fontMetrics().height() + 3)
        rect.moveLeft(max(area.left() + 3, min(rect.left(), area.right() - width - 3)))
        if not area.contains(rect) or any(rect.intersects(other) for other in occupied):
            return None
        painter.fillRect(rect, QColor("#f2f8f7"))
        painter.setPen(QColor(color))
        painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, label)
        self._dimension_labels.append(label)
        return rect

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
        self._dimension_labels = []
        requests = []
        occupied = []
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
        label_step = step * max(1, math.ceil(46 / (scale * step)))
        for centimetres in range(-lateral_ticks * step, lateral_ticks * step + 1, step):
            x = origin.x() + centimetres * scale
            painter.setPen(QPen(QColor("#dce5ee"), 1))
            painter.drawLine(QPointF(x, origin.y()), QPointF(x, grid_top))
            if centimetres % label_step == 0:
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
        for degrees in ((owner.geometry.angle(30), owner.geometry.angle(150)) if owner.geometry else (30, 150)):
            r = math.radians(degrees)
            painter.drawLine(origin, self._project(extent * math.cos(r), extent * math.sin(r), scale, origin))
        scanning = bool(owner.data.get("diagnostic_scan") or owner.data.get("scan_status") in (1, 2))
        if scanning and owner.fresh:
            degrees = owner.data.get("scan_angle_deg", 90)
            if owner.geometry and type(degrees) in (int, float) and 30 <= degrees <= 150:
                degrees = owner.geometry.angle(degrees)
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
            previous_angle = None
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
                if previous is not None:
                    # Dashed historical/equal-range segments only connect
                    # consecutive observed slots; they are never a box outline.
                    uncertain = not analysis.current or analysis.nearly_equal_ranges or point.angle_deg-previous_angle > 5
                    painter.setPen(QPen(color, 2.5 if selected else 1.5,
                                        Qt.PenStyle.DashLine if uncertain else Qt.PenStyle.SolidLine))
                    painter.drawLine(previous, xy)
                painter.setPen(QPen(QColor("#ffffff"), 1))
                painter.setBrush((QColor("#087b6a") if point.index >= 18 else QColor("#7652b5"))
                                 if point.index >= 13 and analysis.current else color)
                if point.index >= 13:
                    painter.drawRect(QRectF(xy.x()-4,xy.y()-4,8,8))
                else:
                    painter.drawEllipse(xy, 5 if selected else 4, 5 if selected else 4)
                self._hits.append((xy, point, group_index))
                previous = xy
                previous_angle = point.angle_deg

        # Purple squares are separately acquired fine medians, never a fitted
        # box or an interpolated outline. The aperture shows the targeted region.
        fine_current = owner.fresh and owner.data.get("servo_pwm_status",0) <= 1 and not owner.data.get("scan_pwm_fault") and (
            analysis.current or (owner.data.get("scan_status") == 2 and owner.data.get("scan_phase") == 2))
        fine_color = QColor("#7652b5" if fine_current else "#a7b2be")
        for point in (() if any(p.index>=13 for p in analysis.points) else owner.fine_points):
            xy = self._project(point.right_cm, point.forward_cm, scale, origin)
            if not area.contains(xy):
                clipped += 1
                continue
            painter.setPen(QPen(QColor("#ffffff"), 1))
            painter.setBrush(fine_color)
            painter.drawRect(QRectF(xy.x()-4, xy.y()-4, 8, 8))
            self._hits.append((xy, point, -1))

        # Orange intervals show where foreground/background transitions were
        # sampled. The real edge is not measured at their midpoint.
        if analysis.current:
            brackets = ([(boundary, False) for boundary in analysis.boundaries]
                        if not analysis.nearly_equal_ranges or analysis.width_available or analysis.calibration_label else [])
            brackets.extend((boundary, True) for boundary in analysis.edge_candidates)
            for boundary, possible in brackets:
                inner, outer = boundary.lateral_interval_cm
                a = self._project(inner, boundary.depth_cm, scale, origin)
                b = self._project(outer, boundary.depth_cm, scale, origin)
                if area.contains(a) and area.contains(b):
                    painter.setPen(QPen(QColor("#b86a0a"), 3 if possible else 5,
                                        Qt.PenStyle.DashLine if possible else Qt.PenStyle.SolidLine))
                    painter.drawLine(a, b)
                    for edge in (a, b):
                        painter.drawLine(QPointF(edge.x(), edge.y() - 5), QPointF(edge.x(), edge.y() + 5))
                    angles = boundary.angle_interval
                    label = (f"Search {boundary.side} {angles[0]:.1f}–{angles[1]:.1f}°" if possible and boundary.inferred
                             else f"{'Possible ' if possible else 'Tentative ' if boundary.inferred else ''}"
                                  f"{boundary.side.title()} edge {angles[0]:.1f}–{angles[1]:.1f}°")
                    requests.append(((a + b) / 2, label, "#935300"))

        if analysis.width_available and analysis.foreground:
            group = analysis.foreground
            left = min(group.points, key=lambda p: p.right_cm)
            right = max(group.points, key=lambda p: p.right_cm)
            dimension_y = min(extent * .78, max(p.forward_cm for p in group.points) + max(6, extent * .11))
            if (max(abs(left.right_cm), abs(right.right_cm)) <= lateral_extent and
                    max(p.forward_cm for p in group.points) <= extent):
                rect = self._dimension(painter, area, scale, origin, left.right_cm, right.right_cm,
                    dimension_y, f"Sampled span {analysis.acoustic_span_cm:.0f} cm", "#526b7c", True)
                if rect is not None:
                    occupied.append(rect.adjusted(0, -2, 0, 8))
                if analysis.estimated_width_cm is not None:
                    edge_x = sorted(boundary.midpoint_right_cm for boundary in analysis.boundaries)
                    rect = self._dimension(painter, area, scale, origin, edge_x[0], edge_x[1],
                        min(extent * .94, dimension_y + max(9, 34 / scale)),
                        f"Est. width ≈ {analysis.estimated_width_cm:.0f} cm*" + (" · low confidence" if analysis.inferred_edges else ""), "#116c58", occupied=occupied)
                    if rect is not None:
                        occupied.append(rect.adjusted(0, -2, 0, 8))

        if not analysis.current:
            occupied.append(QRectF(area.left(), area.top(), area.width(), 24))
        occupied.extend(QRectF(xy.x() - 8, xy.y() - 8, 16, 16) for xy, _, _ in self._hits)
        mode = owner.labels_combo.currentData()
        if mode != "off":
            # Foreground labels take priority if annotation space is limited.
            for xy, point, group_index in sorted(self._hits,
                    key=lambda hit: (hit[2] != analysis.foreground_index, abs(hit[1].index - 6))):
                number = scan_point_label(point, owner.data)
                label = (f"{number} {point.angle_deg}° · {point.range_cm:g} cm"
                         if mode == "ranges" else number)
                requests.append((xy, label, "#526b7c" if not analysis.current else "#08717e"))
        hidden_labels = self._annotate(painter, area, requests, occupied)

        # The origin icon is symbolic; its drawn dimensions are not a measured footprint.
        painter.restore()
        painter.setPen(QPen(QColor("#244f7d"), 1.5))
        painter.setBrush(QColor("#d8e7f5"))
        painter.drawPolygon(QPolygonF((QPointF(origin.x(), origin.y() - 12),
                                      QPointF(origin.x() - 7, origin.y() + 1),
                                      QPointF(origin.x() + 7, origin.y() + 1))))
        painter.setPen(QColor("#244f7d"))
        footer = ("Axis projections · measured model · echo bearing unknown" if owner.geometry else
                  "* Edge-midpoint model; physical width uncalibrated" if analysis.width_available else
                  "Projected echoes; physical sensor movement unverified")
        if hidden_labels:
            footer = f"{hidden_labels} labels hidden · hover any return for details"
        painter.drawText(QRectF(3, origin.y() + 25, self.width() - 6, 18),
                         Qt.AlignmentFlag.AlignCenter,
                         painter.fontMetrics().elidedText(footer, Qt.TextElideMode.ElideRight, self.width() - 6))
        painter.drawText(QRectF(origin.x() + 10, origin.y() - 16, 90, 16),
                         Qt.AlignmentFlag.AlignLeft, "Pivot (0, 0)" if owner.geometry else "Robot (0, 0)")
        if clipped:
            painter.setPen(QColor("#7a6542"))
            painter.drawText(QRectF(80, 3, max(1, self.width() - 87), 20),
                             Qt.AlignmentFlag.AlignRight, f"{clipped} returns outside view · zoom out")
        if not analysis.current:
            painter.setPen(QColor("#8a6267"))
            painter.drawText(QRectF(grid_left, grid_top + 5, area.width(), 20),
                             Qt.AlignmentFlag.AlignCenter, "HISTORICAL · rescan while stopped")

    def mouseMoveEvent(self, event):
        position = event.position()
        for xy, point, group_index in self._hits:
            if math.hypot(position.x() - xy.x(), position.y() - xy.y()) <= 10:
                coarse = coarse_scan(self.owner.data)
                number = scan_point_label(point, self.owner.data).lstrip("#")
                self.setToolTip(f"Return {number}/{5 if coarse else 13} · group {group_index + 1}\n"
                                f"Angle {point.angle_deg}° · slant range {point.range_cm:g} cm\n"
                                f"Right {point.right_cm:.1f} cm · forward {point.forward_cm:.1f} cm\n"
                                "Acoustic reflection, not a verified physical edge")
                self.owner.point_readout.setText(f"#{number} · {point.angle_deg}° · {point.range_cm:g} cm slant"
                    f" · lateral {point.right_cm:.1f}, forward {point.forward_cm:.1f} cm")
                return
        self.setToolTip("Top-down ultrasonic returns. Hover a point for angle, slant range and projected position.")

    def leaveEvent(self, event):
        self.owner.point_readout.setText("Hover a return for angle, range and position. Lines join sampled echoes only.")
        super().leaveEvent(event)


class ObstacleView(QWidget):
    """Drop-in desktop view. Rich updates use set_profile(snapshot, fresh)."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(320, 360)
        self.data = {}
        self.fresh = False
        self.distances = []
        self.fine_points = ()
        self.geometry = None
        self.analysis = analyze_profile([], current=False, ready=False)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)
        controls = QHBoxLayout()
        title = QLabel("Top-down returns")
        title.setStyleSheet("font-weight: bold; color: #25445f")
        controls.addWidget(title)
        controls.addStretch()
        self.scale_combo = QComboBox()
        for label, value in (("Auto focus", "focus"), ("Fit all", "all"),
                             ("50 cm", 50), ("100 cm", 100), ("200 cm", 200), ("400 cm", 400)):
            self.scale_combo.addItem(label, value)
        self.scale_combo.currentIndexChanged.connect(self._refresh_canvas)
        controls.addWidget(self.scale_combo)
        layout.addLayout(controls)
        annotation_controls = QHBoxLayout()
        self.labels_combo = QComboBox()
        self.labels_combo.addItem("Point IDs", "ids")
        self.labels_combo.addItem("Angle + range", "ranges")
        self.labels_combo.addItem("No labels", "off")
        self.labels_combo.setToolTip("Point IDs match the thirteen commanded angle slots. Full labels show slant range, not physical edges.")
        self.labels_combo.currentIndexChanged.connect(self._refresh_canvas)
        annotation_controls.addWidget(self.labels_combo)
        annotation_controls.addStretch()
        self.rays_check = QCheckBox("Rays")
        self.rays_check.toggled.connect(self._refresh_canvas)
        annotation_controls.addWidget(self.rays_check)
        layout.addLayout(annotation_controls)
        self.status = QLabel("No completed scan")
        self.status.setWordWrap(True)
        self.status.setStyleSheet("color: #526e87")
        layout.addWidget(self.status)
        self.canvas = _ReturnCanvas(self)
        layout.addWidget(self.canvas, 1)
        self.point_readout = QLabel("Hover a return for angle, range and position. Lines join sampled echoes only.")
        self.point_readout.setWordWrap(True)
        self.point_readout.setStyleSheet("color: #526e87; font-size: 11px")
        layout.addWidget(self.point_readout)
        self.summary = QLabel("Width unresolved")
        self.summary.setWordWrap(True)
        self.summary.setStyleSheet("font-weight: bold; color: #1b635b")
        layout.addWidget(self.summary)
        self.details = QLabel()
        self.details.setWordWrap(True)
        self.details.setStyleSheet("color: #675a43")
        layout.addWidget(self.details)
        self.limit = QLabel("Teal: nearest group · gray: farther / historical returns · orange: sampled edge-angle bracket.\n"
                            "Sampled span uses measured points. Estimated width uses bracket midpoints; calibrated physical width is unavailable.")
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
        self.fine_points = fine_points(self.data)
        coarse = coarse_scan(self.data)
        self.labels_combo.setToolTip("Point IDs match the five coarse positions." if coarse else
                                    "Point IDs match the thirteen commanded angle slots. Full labels show slant range, not physical edges.")
        scanning = bool(self.data.get("diagnostic_scan") or self.data.get("scan_status") in (1, 2))
        self.analysis = analyze_profile(self.distances, current=self.fresh,
            age_ms=self.data.get("profile_age_ms", 65535), ready=bool(self.data.get("profile_ready")),
            scanning=scanning, hardware_enabled=bool(self.data.get("ultrasonic_enabled", True)),
            servo_pwm_status=self.data.get("servo_pwm_status", 0), scan_pwm_fault=bool(self.data.get("scan_pwm_fault")), coarse=coarse,
            no_return_mask=self.data.get("scan_no_return_mask",0) if self.data.get("feature_revision")==3 else 0)
        if self.data.get("scan_targeted") and self.data.get("fine_start_deg"):
            self.analysis = analyze_targeted_profile(self.data,current=self.fresh)
        elif not coarse and (self.data.get("fine_start_deg") or self.data.get("edge_probes")):
            self.analysis = analyze_detailed_profile(self.data,current=self.fresh)
        if self.geometry is not None:
            self.analysis = analyze_geometry(self.data, self.geometry, current=self.fresh)
            self.fine_points = tuple(p for p in self.analysis.points if 13 <= p.index < 18)
        self.limit.setText("Points are conditional axis projections of Tx/Rx path length; echo bearing is unknown. "
            "Orange intervals use the measured model; bounds include entered parameter uncertainty. "
            "Independent validation required." if self.analysis.calibration_label else
            "Teal: nearest group · gray: farther / historical returns · orange: sampled edge-angle bracket.\n"
            "Sampled span uses measured points. Estimated width uses bracket midpoints; calibrated physical width is unavailable.")
        result = self.data.get("scan_status", 0)
        result_label = SCAN_RESULTS[result] if isinstance(result, int) and 0 <= result < len(SCAN_RESULTS) else "UNKNOWN"
        count = self.data.get("scan_valid_rays", len(self.analysis.points))
        age = self.data.get("profile_age_ms", 65535)
        age_label = f"{age / 1000:.1f} s" if isinstance(age, (int, float)) and age < 65535 else "unknown"
        current_label = "current" if self.analysis.current else "not current"
        if coarse:
            result_label = "COARSE SCANNING" if scanning else "COARSE COMPLETE"
        if self.data.get("scan_targeted"):
            result_label = ("FINE SCANNING · 5° steps" if scanning and self.data.get("fine_start_deg")
                            else "COARSE SCANNING · 30° steps" if scanning
                            else "COARSE + FINE " + SCAN_RESULTS[result])
        follow_up = edge_follow_up(self.data)
        if follow_up:
            result_label = "EDGE FOLLOW-UP · 10° grid" if scanning else "EDGE FOLLOW-UP " + SCAN_RESULTS[result]
        self.status.setText(f"{result_label} · {count}/{11 if follow_up else 5 if coarse else 13} valid grid samples · profile age {age_label} · {current_label}")
        if self.data.get("fine_start_deg"):
            self.status.setText(self.status.text() + f" · {len(self.fine_points)}/5 fine medians (purple squares F1–F5)")
        if self.data.get("edge_probes"):
            self.status.setText(self.status.text() + f" · {len(self.data['edge_probes'])} edge probes (E)")
        if self.analysis.width_available:
            lower, upper = self.analysis.sampling_span_interval_cm
            estimate = self.analysis.estimated_width_cm
            qualifier = self.analysis.calibration_label or (
                "uncalibrated · original grid" if "coarse_grid_fallback" in self.analysis.reason_codes else
                "uncalibrated · low confidence (similar ranges)" if self.analysis.nearly_equal_ranges else
                "uncalibrated · low confidence (no-return edges)" if self.analysis.inferred_edges else "uncalibrated")
            self.summary.setText(f"Estimated object width ≈ {estimate:.0f} cm · {qualifier}" if estimate is not None
                                 else "Object width model unresolved · sampled acoustic span available")
            right_edge, left_edge = self.analysis.edge_angle_intervals
            bracket = (f"Edge angles: right {right_edge[0]:.1f}–{right_edge[1]:.1f}°, left {left_edge[0]:.1f}–{left_edge[1]:.1f}°. "
                       f"Model bounds ≈ {lower:.0f}–{upper:.0f} cm (local flat-face assumption; "
                       + ("entered geometry/beam uncertainty included)." if self.geometry else "beam error excluded)."))
            firmware_note = (" Firmware still reports unresolved edges; this view is advisory."
                             if self.data.get("apparent_width_available") == 0 else "")
            self.details.setText(f"Observed return span {self.analysis.acoustic_span_cm:.0f} cm. "
                                 + self.analysis.reason + " " + bracket + firmware_note)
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
        points = self.analysis.points + self.fine_points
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
