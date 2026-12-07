"""Colors and the Qt stylesheet: dark, compact, low-glare."""

BG = "#0f1216"
PANEL = "#151a20"
RAISED = "#1b2129"
BORDER = "#29313b"
TEXT = "#d9dfe7"
MUTED = "#8a95a3"
ACCENT = "#3fb6a8"
WARNING = "#e3a948"
DANGER = "#d64545"
SUCCESS = "#57c27a"
DISABLED = "#59626d"

LEVEL_COLORS = {"DEBUG": MUTED, "INFO": TEXT, "WARNING": WARNING, "ERROR": DANGER,
                "CRITICAL": DANGER}

STYLESHEET = f"""
QWidget {{ background: {BG}; color: {TEXT}; font-size: 12px; }}
QMainWindow::separator {{ background: {BORDER}; }}
QFrame#header, QFrame#footer {{ background: {PANEL}; border: 0; }}
QFrame#header {{ border-bottom: 1px solid {BORDER}; }}
QFrame#footer {{ border-top: 1px solid {BORDER}; }}
QLabel {{ background: transparent; }}
QLabel#wordmark {{ color: {TEXT}; font-size: 15px; font-weight: 700; letter-spacing: 6px; }}
QLabel#pageTitle {{ font-size: 14px; font-weight: 700; }}
QLabel#sectionTitle {{ color: {MUTED}; font-size: 11px; font-weight: 700;
    text-transform: uppercase; letter-spacing: 1px; padding-top: 4px; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#warning {{ color: {WARNING}; }}
QLabel#danger {{ color: {DANGER}; font-weight: 700; }}
QLabel#mode {{ font-weight: 700; }}
QLabel#value {{ font-family: Menlo, Consolas, monospace; }}
QFrame#section {{ background: {PANEL}; border: 1px solid {BORDER}; border-radius: 4px; }}
QFrame#cameraFrame {{ background: #000000; border: 0; }}
QListWidget#navigation {{ background: {PANEL}; border: 0; outline: 0; padding: 4px 0; }}
QListWidget#navigation::item {{ padding: 7px 12px; border-left: 3px solid transparent; }}
QListWidget#navigation::item:selected {{ background: {RAISED}; color: {TEXT};
    border-left: 3px solid {ACCENT}; }}
QListWidget#navigation::item:hover {{ background: {RAISED}; }}
QPlainTextEdit {{ background: #0b0e11; border: 0; font-family: Menlo, Consolas, monospace;
    font-size: 11px; selection-background-color: #2d5a55; }}
QScrollArea {{ border: 0; }}
QSplitter::handle {{ background: {BORDER}; }}
QSplitter::handle:horizontal {{ width: 3px; }}
QSplitter::handle:vertical {{ height: 3px; }}
QPushButton {{ background: {RAISED}; border: 1px solid {BORDER}; border-radius: 3px;
    padding: 4px 10px; }}
QPushButton:hover {{ border-color: {ACCENT}; }}
QPushButton:pressed {{ background: #232b35; }}
QPushButton:checked {{ background: #1f3b38; border-color: {ACCENT}; }}
QPushButton:disabled {{ color: {DISABLED}; border-color: #20262d; }}
QPushButton#toggle {{ background: transparent; border: 0; padding: 4px 8px; color: {MUTED}; }}
QPushButton#toggle:checked {{ color: {TEXT}; background: transparent; }}
QPushButton#stop {{ background: {DANGER}; border: 1px solid #f06a6a; color: white;
    font-weight: 800; padding: 6px 18px; }}
QPushButton#stop:hover {{ background: #e45757; }}
QPushButton#motion {{ padding: 4px 12px; font-weight: 700; color: {WARNING}; }}
QPushButton#motion:checked {{ color: {SUCCESS}; }}
QPushButton#jog {{ min-width: 52px; font-family: Menlo, Consolas, monospace; }}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {{ background: #0b0e11;
    border: 1px solid {BORDER}; border-radius: 3px; padding: 2px 4px; }}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{
    border-color: {ACCENT}; }}
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled {{
    color: {DISABLED}; background: {PANEL}; border-color: #20262d; }}
QCheckBox:disabled {{ color: {DISABLED}; }}
QComboBox QAbstractItemView {{ background: {RAISED}; selection-background-color: #2d5a55; }}
QCheckBox {{ background: transparent; spacing: 6px; }}
QCheckBox::indicator {{ width: 12px; height: 12px; border: 1px solid #4a5562;
    border-radius: 2px; background: #0b0e11; }}
QCheckBox::indicator:checked {{ background: {ACCENT}; border-color: {ACCENT}; }}
QCheckBox::indicator:disabled {{ border-color: #2a3038; background: #14181d; }}
QProgressBar {{ background: #0b0e11; border: 1px solid {BORDER}; border-radius: 3px;
    height: 10px; text-align: center; font-size: 10px; }}
QProgressBar::chunk {{ background: {ACCENT}; }}
QSlider::groove:horizontal {{ height: 4px; background: {BORDER}; }}
QSlider::handle:horizontal {{ width: 12px; margin: -5px 0; background: {ACCENT};
    border-radius: 6px; }}
QSlider::handle:horizontal:disabled {{ background: #3a434e; }}
QToolTip {{ background: {RAISED}; color: {TEXT}; border: 1px solid {BORDER}; }}
"""
