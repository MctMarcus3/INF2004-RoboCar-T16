"""Main-thread Qt log view with bounded display and background exports."""
import json
import threading
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QComboBox, QPushButton,
                              QCheckBox, QPlainTextEdit, QLabel, QFileDialog)
from sensor_logging import SUBSYSTEMS, SEVERITIES


class DebugLogPanel(QWidget):
    export_finished = Signal(str)

    def __init__(self, store):
        super().__init__()
        self.store = store
        self._revision = -1
        self._filter = None
        self._last_refresh = 0
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        row = QGridLayout()
        self.subsystem = QComboBox()
        self.subsystem.addItems(("All subsystems",) + SUBSYSTEMS)
        self.severity = QComboBox()
        self.severity.addItems(SEVERITIES)
        self.pause = QCheckBox("Pause view")
        self.pause.setToolTip("Incoming logs continue into the bounded buffer while the view is paused")
        clear = QPushButton("Clear")
        clear.clicked.connect(self.clear)
        self.export_button = QPushButton("Export logs…")
        self.export_button.clicked.connect(self.export)
        for column, widget in enumerate((QLabel("Subsystem"), self.subsystem,
                                          QLabel("Minimum severity"), self.severity)):
            row.addWidget(widget, 0, column)
        row.addWidget(self.pause, 1, 0, 1, 2)
        row.addWidget(clear, 1, 2)
        row.addWidget(self.export_button, 1, 3)
        row.setColumnStretch(1, 1)
        row.setColumnStretch(3, 1)
        layout.addLayout(row)
        self.status = QLabel("0 records • 2000 maximum • newest 250 displayed • exports ≤4 MiB")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setMaximumBlockCount(250)
        self.text.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        layout.addWidget(self.text, 1)
        self.export_finished.connect(self.export_done)

    def selected(self):
        subsystem = "all" if self.subsystem.currentIndex() == 0 else self.subsystem.currentText()
        return self.store.filtered(subsystem, self.severity.currentText())

    def refresh(self, now):
        if self.pause.isChecked() or now - self._last_refresh < 0.25:
            return
        self._last_refresh = now
        filters = (self.subsystem.currentIndex(), self.severity.currentText())
        if self._revision == self.store.revision and self._filter == filters:
            return
        self._revision, self._filter = self.store.revision, filters
        selected = self.selected()
        self.text.setPlainText("\n".join(
            f"{r['utc'][11:23]}Z {r['severity']:5} {r['subsystem']:10} {r['event']} "
            f"[boot {r['session_id']} uptime {r['robot_uptime_ms']} ms] "
            + json.dumps(r['fields'], ensure_ascii=False, separators=(',', ':')) for r in selected[-250:]))
        self.text.verticalScrollBar().setValue(self.text.verticalScrollBar().maximum())
        self.status.setText(f"UTC • {len(self.store.records)} buffered / {len(selected)} matching • "
                            f"{self.store.evicted} oldest evicted • {self.store.diagnostic_rejected} debug frames rejected • "
                            "exports ≤4 MiB; raw values require validity checks")

    def clear(self):
        self.store.clear()
        self.text.clear()
        self._revision = -1
        self.status.setText("Logs cleared; collection continues in the bounded buffer.")

    def export(self):
        path, chosen = QFileDialog.getSaveFileName(self, "Export selected sensor logs", "robot-debug.jsonl",
                                                  "JSON Lines (*.jsonl);;CSV (*.csv)")
        if not path:
            return
        rows = self.selected()  # Snapshot on GUI thread, before the worker starts.
        self.export_button.setEnabled(False)
        self.status.setText("Exporting selected bounded snapshot…")
        def work():
            try:
                count, size = self.store.export_rows(rows, path, "CSV" in chosen or path.lower().endswith(".csv"))
                result = f"Exported {count} records ({size} bytes)."
            except (OSError, ValueError):
                result = "Export failed; check the destination and write permissions."
            try:
                self.export_finished.emit(result)
            except RuntimeError:
                pass  # Window was closed while the bounded export finished.
        threading.Thread(target=work, daemon=True, name="sensor-log-export").start()

    def export_done(self, message):
        self.export_button.setEnabled(True)
        self.status.setText(message)
