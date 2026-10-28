"""Local Qt theme; no external assets, fonts or network dependencies."""

STYLESHEET = """
QMainWindow, QDialog, QWidget#dashboardRoot { background: #eef3f8; color: #23364b; }
QWidget { font-family: 'Segoe UI'; font-size: 12px; color: #23364b; }
QLabel { background: transparent; }
QLabel#pageTitle { font-size: 24px; font-weight: 700; color: #142c45; }
QLabel#subtitle { color: #687d92; font-size: 12px; }
QLabel#value { font-weight: 600; color: #203d59; }
QLabel#fieldCaption { color: #62778c; }
QLabel#metricValue { font-size: 23px; font-weight: 700; color: #087c83; }
QLabel#metricCaption { color: #59748a; font-size: 11px; }
QGroupBox { background: #ffffff; border: 1px solid #dbe4ed; border-radius: 9px;
    margin-top: 13px; padding: 17px 12px 12px; font-weight: 600; }
QGroupBox::title { subcontrol-origin: margin; left: 15px; padding: 0 5px;
    color: #34536f; background: #eef3f8; }
QGroupBox#manualPanel { background: #f8fbfd; border-color: #cfdae5; padding: 0; margin-top: 8px; }
QScrollArea { background: transparent; border: none; }
QScrollArea > QWidget > QWidget { background: #eef3f8; }
QTabWidget::pane { border: none; background: transparent; }
QTabBar::tab { padding: 10px 17px; margin: 0 5px 6px 0; border: 1px solid transparent;
    border-radius: 6px; background: #e4ebf3; color: #587087; }
QTabBar::tab:selected { background: #ffffff; border-color: #d7e2ed; color: #173f64; font-weight: 600; }
QPushButton, QToolButton { background: #ffffff; border: 1px solid #cfdce8;
    border-radius: 6px; padding: 7px 12px; min-height: 18px; color: #294d6f; }
QPushButton:hover, QToolButton:hover { background: #eaf3fb; border-color: #9db6ce; }
QPushButton:pressed, QToolButton:pressed { background: #d9eaf7; }
QPushButton:disabled, QToolButton:disabled { background: #e9eef3; color: #92a0ae; border-color: #dce4eb; }
QPushButton#primary { background: #245d8c; color: #ffffff; border-color: #245d8c; font-weight: 600; }
QPushButton#primary:hover { background: #1e5079; }
QPushButton#primary:disabled { background: #e0e8ef; color: #8398aa; border-color: #dce4eb; }
QPushButton#manualStart { background: #137f68; color: white; border-color: #137f68; font-weight: 700; }
QPushButton#manualStart:disabled { background: #e0e8ed; color: #8294a3; border-color: #d4dfe7; }
QPushButton#manualStop { background: #bb3a42; color: #ffffff; border-color: #bb3a42; font-weight: 700; }
QPushButton#manualStop:hover { background: #a72e36; }
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox { background: #ffffff; padding: 6px 8px; border: 1px solid #d4e0eb;
    border-radius: 5px; min-height: 18px; selection-background-color: #d5e8f7; }
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled { background: #f3f6f9; color: #8193a3; }
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: #4e96bb; }
QProgressBar { background: #e5edf4; border: 1px solid #d3e0eb; border-radius: 5px;
    text-align: center; min-height: 19px; color: #25465e; }
QProgressBar::chunk { background: #9fd4ca; border-radius: 4px; }
QCheckBox { spacing: 7px; }
QPlainTextEdit { background: #ffffff; border: 1px solid #d9e4ee; border-radius: 7px;
    padding: 7px; font-family: Consolas; font-size: 11px; }
QSplitter::handle { background: #e4ebf2; }
QToolTip { background: #17354f; color: #ffffff; border: none; padding: 6px; }
"""
