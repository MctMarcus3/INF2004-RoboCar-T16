"""Compact, signal-only manual driving controls. No network or robot I/O.

The controller owns permission, freshness, acknowledgement and command expiry.
This widget only reports held buttons and cancels a hold when its UI loses scope.
"""
from PySide6.QtCore import QEvent, Signal, Qt
from PySide6.QtWidgets import (
    QCheckBox, QGridLayout, QGroupBox, QLabel, QPushButton, QSizePolicy,
    QVBoxLayout, QWidget,
)


class _ReasonLabel(QLabel):
    """Keep unusually long diagnostics from expanding the persistent controls."""

    def setText(self, value):
        text = " ".join(str(value).split())
        self.setToolTip(text)
        self._full_text = text
        self._fit_text()

    def _fit_text(self):
        text = getattr(self, "_full_text", "")
        words = text[:500].split()
        metrics = self.fontMetrics()
        width = max(60, self.width())
        while words:
            shown = " ".join(words) + ("…" if " ".join(words) != text else "")
            rect = metrics.boundingRect(0, 0, width, 10000, Qt.TextFlag.TextWordWrap, shown)
            if rect.height() <= 42:
                super().setText(shown)
                return
            words.pop()
        super().setText("Details on hover")

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._fit_text()


class DrivePad(QGroupBox):
    arm_requested = Signal()
    stop_requested = Signal()
    direction_pressed = Signal(str)
    direction_released = Signal(str)

    def __init__(self, parent=None):
        super().__init__("Manual MQTT controls", parent)
        self.setObjectName("drivePad")
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.setMinimumHeight(150)
        self.setMaximumHeight(150)
        self._held = None
        self._armed = False

        # Retained as a controller compatibility hook. START is the visible
        # opt-in action; users should not have to discover a second checkbox.
        self.session_check = QCheckBox("Bench session", self)
        self.session_check.hide()
        self.state_badge = QLabel("LOCKED", self)
        self.state_badge.setObjectName("driveBadge")
        self.state_badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.state_badge.setFixedHeight(22)
        self.start_button = QPushButton("START / ENABLE", self)
        self.start_button.setObjectName("driveStart")
        self.start_button.setAccessibleName("Start or enable manual bench session")
        self.start_button.clicked.connect(self.arm_requested)
        self.start_button.setFixedHeight(34)
        self.start_button.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        steps = QLabel("ENABLE → hold an arrow\nGP21 stops on the robot", self)
        steps.setObjectName("driveCaption")
        steps.setWordWrap(True)
        steps.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        left = QWidget(self)
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(5)
        left_layout.addWidget(self.state_badge)
        left_layout.addWidget(self.start_button)
        left_layout.addWidget(steps)
        self.steps_label = steps
        left_layout.addStretch(1)

        self.buttons = {}
        pad = QWidget(self)
        pad.setObjectName("directionKeys")
        grid = QGridLayout(pad)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(5)
        grid.setVerticalSpacing(4)
        for operation, label, row, col in (
            ("FORWARD", "↑  FORWARD", 0, 1),
            ("LEFT", "←  TURN LEFT", 1, 0),
            ("RIGHT", "TURN RIGHT  →", 1, 2),
            ("BACKWARD", "↓  BACKWARD", 2, 1),
        ):
            button = QPushButton(label, pad)
            button.setObjectName("driveDirection")
            button.setProperty("direction", operation)
            button.setFixedHeight(32)
            button.setMinimumWidth(87)
            button.setAutoRepeat(False)
            button.setAccessibleName(operation.capitalize() + ": hold to move, release to stop")
            button.setToolTip("Hold to request " + operation.lower() + "; release to stop.")
            button.installEventFilter(self)
            button.released.connect(lambda op=operation: self._release(op))
            self.buttons[operation] = button
            grid.addWidget(button, row, col)
        self.stop_button = QPushButton("■  STOP", pad)
        self.stop_button.setObjectName("driveStop")
        self.stop_button.setFixedHeight(32)
        self.stop_button.setMinimumWidth(87)
        self.stop_button.setAccessibleName("Stop and disarm manual session")
        self.stop_button.setToolTip("Stop motion and disarm the manual session.")
        self.stop_button.clicked.connect(self._stop)
        grid.addWidget(self.stop_button, 1, 1)
        for column in range(3):
            grid.setColumnStretch(column, 1)

        right = QWidget(self)
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(5)
        self.hold_caption = QLabel("Hold a direction to move;\nrelease stops.", right)
        self.hold_caption.setObjectName("driveHoldCaption")
        self.hold_caption.setWordWrap(True)
        self.hold_caption.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.feedback_label = QLabel("Range: —    Telemetry: —", right)
        self.feedback_label.setObjectName("driveFeedback")
        self.feedback_label.setWordWrap(True)
        self.feedback_label.setMaximumHeight(30)
        self.feedback_label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.status_label = _ReasonLabel(right)
        self.status_label.setObjectName("driveReason")
        self.status_label.setWordWrap(True)
        self.status_label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.status_label.setMaximumHeight(44)
        right_layout.addWidget(self.hold_caption)
        right_layout.addWidget(self.feedback_label)
        right_layout.addWidget(self.status_label)
        right_layout.addStretch(1)

        layout = QGridLayout(self)
        layout.setContentsMargins(12, 23, 12, 10)
        layout.setHorizontalSpacing(12)
        layout.setVerticalSpacing(0)
        layout.addWidget(left, 0, 0)
        layout.addWidget(pad, 0, 1)
        layout.addWidget(right, 0, 2)
        layout.setColumnMinimumWidth(0, 145)
        layout.setColumnMinimumWidth(1, 285)
        layout.setColumnMinimumWidth(2, 130)
        layout.setColumnStretch(0, 2)
        layout.setColumnStretch(1, 4)
        layout.setColumnStretch(2, 3)
        self.setStyleSheet("""
            QGroupBox#drivePad { background: #ffffff; border: 1px solid #cbd9e7;
                border-radius: 10px; margin-top: 10px; padding: 0; }
            QGroupBox#drivePad::title { subcontrol-origin: margin; left: 15px;
                padding: 0 5px; color: #294d6f; font-weight: 700; }
            QLabel#driveBadge { background: #fff1d9; color: #805715;
                border: 1px solid #efd8ac; border-radius: 5px;
                font-size: 11px; font-weight: 700; }
            QLabel#driveBadge[state="armed"] { background: #dbf3eb;
                color: #12664f; border-color: #b3ddce; }
            QLabel#driveBadge[state="driving"] { background: #dcebfc;
                color: #174f83; border-color: #abccec; }
            QLabel#driveCaption { color: #687d92; font-size: 10px; }
            QLabel#driveHoldCaption { color: #294d6f; font-size: 11px; font-weight: 600; }
            QLabel#driveReason { color: #785425; font-size: 10px; }
            QLabel#driveFeedback { color: #294d6f; font-size: 10px; }
            QPushButton#driveStart, QPushButton#driveDirection,
            QPushButton#driveStop { padding: 0 5px; min-height: 30px; max-height: 30px;
                border-radius: 6px; font-size: 11px; font-weight: 700; }
            QPushButton#driveStart { background: #12765f; color: white;
                border: 1px solid #0c6853; }
            QPushButton#driveStart:hover { background: #0e674f; }
            QPushButton#driveDirection { background: #276393; color: white;
                border: 1px solid #1a507e; }
            QPushButton#driveDirection:hover { background: #1b5482; }
            QPushButton#driveDirection:pressed { background: #103e65;
                border: 2px solid #82b8e2; }
            QPushButton#driveStart:disabled, QPushButton#driveDirection:disabled {
                background: #edf2f7; color: #8193a7; border: 1px solid #d3dee9; }
            QPushButton#driveStop { background: #bd3545; color: white;
                border: 1px solid #a92635; }
            QPushButton#driveStop:hover { background: #a82c3b; }
            QPushButton#driveStop:pressed { background: #922330; }
        """)
        self.set_indicator(armed=False, reason="Connect to the broker and wait for a live robot heartbeat.")

    def set_indicator(self, *, armed, pending=False, direction="HOLD", can_start=False, reason=""):
        """Reflect controller readiness without changing its session opt-in.

        Call only with controller-approved states. Enabling this display never
        grants firmware permission or publishes a command.
        """
        self._armed = bool(armed)
        if not self._armed:
            self.cancel_hold()
        self.start_button.setEnabled(bool(can_start and not armed and not pending))
        for button in self.buttons.values():
            button.setEnabled(bool(armed and not pending))
        self.stop_button.setEnabled(True)
        if pending:
            text, state = "ENABLING…", "locked"
        elif armed:
            moving = str(direction).upper() not in ("", "HOLD", "STOP", "NONE")
            text, state = (("DRIVING · " + str(direction).upper(), "driving")
                           if moving else ("ARMED · READY", "armed"))
        elif can_start:
            text, state = "READY TO ENABLE", "locked"
        else:
            text, state = "LOCKED", "locked"
        self.state_badge.setText(text)
        self.state_badge.setProperty("state", state)
        self.state_badge.style().unpolish(self.state_badge)
        self.state_badge.style().polish(self.state_badge)
        self.status_label.setText(reason or (
            "Hold an arrow. Release or STOP to stop." if armed else
            "Press GP20 on the robot, then START / ENABLE."))

    def _press(self, operation):
        if not self.buttons[operation].isEnabled():
            return
        if self._held == operation:
            return
        self.cancel_hold()
        self._held = operation
        self.direction_pressed.emit(operation)

    def _release(self, operation):
        if self._held != operation:
            return
        self._held = None
        self.direction_released.emit(operation)

    def cancel_hold(self):
        """Release a held request once; does not publish or arm the robot."""
        operation = self._held
        if operation is None:
            return
        self._held = None
        self.buttons[operation].setDown(False)
        self.direction_released.emit(operation)

    def _stop(self):
        self.cancel_hold()
        self.stop_requested.emit()

    def eventFilter(self, watched, event):
        operation = watched.property("direction")
        event_type = event.type()
        # Qt can emit pressed again when a held pointer re-enters a button.
        # Only a new mouse press or space-key press may start a direction.
        if ((event_type in (QEvent.Type.MouseButtonPress, QEvent.Type.MouseButtonDblClick) and
             event.button() == Qt.MouseButton.LeftButton) or
            (event_type == QEvent.Type.KeyPress and event.key() == Qt.Key.Key_Space and not event.isAutoRepeat())):
            self._press(operation)
        if operation == self._held:
            if (event_type in (QEvent.Type.FocusOut, QEvent.Type.Hide, QEvent.Type.Leave)
                    or (event_type == QEvent.Type.EnabledChange and not watched.isEnabled())):
                self.cancel_hold()
        return super().eventFilter(watched, event)

    def hideEvent(self, event):
        self.cancel_hold()
        super().hideEvent(event)
