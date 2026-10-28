"""Render labelled synthetic sonar fixtures offscreen; no robot/network I/O."""
import math
import os
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget

from obstacle_view import ObstacleView
from sonar_profile import ANGLES


def render(name, title, ranges, *, size=(860, 680), age=200, mode="ids"):
    shell = QWidget()
    shell.setStyleSheet("QWidget { background: #eef4fa; color: #243f56; }"
                        "QComboBox { background: white; padding: 4px; } ")
    layout = QVBoxLayout(shell)
    heading = QLabel("SYNTHETIC SOFTWARE FIXTURE · " + title)
    heading.setWordWrap(True)
    layout.addWidget(heading)
    view = ObstacleView()
    view.labels_combo.setCurrentIndex(view.labels_combo.findData(mode))
    view.set_profile(dict(scan_distances_cm=ranges, profile_ready=1,
        profile_age_ms=age, scan_status=4, ultrasonic_enabled=1,
        scan_valid_rays=sum(value > 0 for value in ranges), servo_pwm_status=1), True)
    layout.addWidget(view)
    shell.resize(*size)
    shell.show()
    app.processEvents()
    path = Path(__file__).with_name(name)
    shell.grab().save(str(path))
    print(path)
    shell.close()


if __name__ == "__main__":
    app = QApplication.instance() or QApplication([])
    font_path = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts/segoeui.ttf"
    identifier = QFontDatabase.addApplicationFont(str(font_path))
    families = QFontDatabase.applicationFontFamilies(identifier)
    app.setFont(QFont(families[0] if families else "Segoe UI", 9))
    box = [round(40 / math.sin(math.radians(angle))) if 4 <= index <= 8 else 120
           for index, angle in enumerate(ANGLES)]
    render("sonar-bounded-synthetic-preview.png", "bracketed flat face; approximate width", box)
    expired = [71] * 13
    expired[11] = 0
    render("sonar-historical-synthetic-preview.png", "expired equal-range scan; width unresolved", expired, age=25719)
    render("sonar-narrow-synthetic-preview.png", "narrow viewport; angle/range labels", box,
           size=(380, 670), mode="ranges")
