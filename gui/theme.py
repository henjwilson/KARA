"""Shared charcoal workstation palette and compact native Qt styling."""

BG = "#101113"
PANEL = "#1b1d20"
RAISED = "#24262b"
ACTION = "#30333a"
BORDER = "#30333a"
TEXT = "#e8eaed"
SECONDARY = "#a8adb5"
MUTED = "#858c96"
ACCENT = "#74b8ae"
WARNING = "#e2b45d"
DANGER = "#e05d64"
SUCCESS = "#62bc8b"
DISABLED = "#656b74"

LEVEL_COLORS = {"DEBUG": MUTED, "INFO": SECONDARY, "WARNING": WARNING,
                "ERROR": DANGER, "CRITICAL": DANGER}

STYLESHEET = f"""
QWidget {{ background: transparent; color: {TEXT}; font-size: 13px; }}
QWidget#applicationRoot {{ background: {BG}; }}
QMainWindow::separator {{ background: {BORDER}; }}
QFrame#header, QFrame#footer {{ background: {BG}; border: 0; }}
QFrame#footer, QFrame#footer QWidget {{ font-size: 12px; }}
QLabel {{ background: transparent; }}
QLabel#wordmark {{ color: {TEXT}; font-size: 24px; font-weight: 600; letter-spacing: 3px; }}
QLabel#pageTitle {{ font-size: 20px; font-weight: 600; }}
QLabel#sectionTitle {{ color: {SECONDARY}; font-size: 15px; font-weight: 600; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#warning {{ color: {WARNING}; }}
QLabel#danger {{ color: {DANGER}; font-weight: 600; }}
QLabel#mode {{ font-weight: 600; }}
QLabel#value {{ font-family: Menlo, Consolas, monospace; color: {SECONDARY}; }}
QFrame#section {{ background: transparent; border: 0; border-radius: 0; }}
QFrame#workspace {{ background: {PANEL}; border: 0; border-radius: 12px; }}
QWidget#consolePanel, QWidget#menuPanel {{ background: {PANEL}; border: 0; border-radius: 12px; }}
QFrame#cameraViewport {{ background: transparent; border: 0; border-radius: 13px; }}
QListWidget#navigation {{ background: transparent; border: 0; outline: 0; padding: 10px 8px; }}
QListWidget#navigation::item {{ min-height: 26px; padding: 4px 10px; margin: 1px 0;
    background: transparent; border: 0; border-left: 2px solid transparent;
    border-radius: 5px; }}
QListWidget#navigation::item:selected {{ background: #2b3735; color: {TEXT};
    border-left: 2px solid {ACCENT}; }}
QListWidget#navigation::item:hover {{ background: #292c31; color: {TEXT}; }}
QPlainTextEdit {{ background: transparent; border: 0; font-family: Menlo, Consolas, monospace;
    font-size: 12px; selection-background-color: #35534e; }}
QScrollArea, QAbstractScrollArea {{ background: transparent; border: 0; }}
QAbstractScrollArea::viewport {{ background: transparent; border: 0; }}
QScrollBar:vertical {{ background: transparent; width: 10px; margin: 0; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 0; }}
QScrollBar::handle:vertical, QScrollBar::handle:horizontal {{ background: #454a52;
    border-radius: 4px; min-height: 28px; min-width: 28px; }}
QScrollBar::handle:vertical:hover, QScrollBar::handle:horizontal:hover {{ background: #626a73; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; border: 0; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: transparent; }}
QSplitter::handle {{ background: transparent; }}
QSplitter::handle:hover {{ background: #3d4548; }}
QSplitter::handle:horizontal {{ width: 5px; }}
QSplitter::handle:vertical {{ height: 5px; }}
QPushButton {{ min-height: 28px; background: {ACTION}; border: 1px solid transparent;
    border-radius: 7px; padding: 0 12px; }}
QPushButton:hover {{ background: #3a3e45; }}
QPushButton:focus {{ border-color: {ACCENT}; }}
QPushButton:pressed {{ background: #383c43; }}
QPushButton:checked {{ background: #2b3735; color: {ACCENT}; }}
QPushButton:disabled {{ color: {DISABLED}; background: {PANEL}; }}
QPushButton#toggle {{ background: transparent; border: 0; padding: 0 8px; color: {SECONDARY}; }}
QPushButton#toggle:checked {{ color: {TEXT}; background: transparent; }}
QPushButton#consoleAction {{ padding-left: 6px; padding-right: 6px; }}
QPushButton#stop {{ min-height: 30px; background: {DANGER}; border: 0; border-radius: 10px;
    color: white; font-weight: 600; padding: 0 16px; }}
QPushButton#stop:hover {{ background: #ed6b72; }}
QPushButton#motion {{ padding: 0 12px; font-weight: 600; color: {WARNING}; }}
QPushButton#motion:checked {{ color: {SUCCESS}; }}
QPushButton#jog {{ min-width: 52px; font-family: Menlo, Consolas, monospace; }}
QToolButton#sectionToggle {{ min-height: 28px; background: transparent; border: 0;
    border-radius: 5px; text-align: left; padding: 0 8px; color: {SECONDARY};
    font-size: 14px; font-weight: 600; }}
QToolButton#sectionToggle:hover {{ background: {RAISED}; color: {TEXT}; }}
QPushButton#sidebarToggle {{ min-height: 30px; min-width: 30px; background: transparent;
    border: 0; border-radius: 5px; padding: 0 2px; color: {TEXT}; }}
QPushButton#sidebarToggle:hover {{ background: {RAISED}; color: {ACCENT}; }}
QPushButton#sidebarToggle:checked {{ color: {ACCENT}; }}
QPushButton#floatingSidebarToggle {{ min-height: 32px; min-width: 32px; max-height: 32px;
    max-width: 32px; background: #292d31; border: 1px solid #3b4147; border-radius: 8px;
    padding: 0; color: {TEXT}; }}
QPushButton#floatingSidebarToggle:hover {{ background: #363c40; border-color: {ACCENT}; }}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {{ min-height: 32px; background: {RAISED};
    border: 1px solid {BORDER}; border-radius: 5px; padding: 2px 6px; }}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{ border-color: {ACCENT}; }}
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled {{
    color: {DISABLED}; background: {PANEL}; border-color: {BORDER}; }}
QCheckBox:disabled {{ color: {DISABLED}; }}
QComboBox QAbstractItemView {{ background: {RAISED}; selection-background-color: #35534e; }}
QCheckBox {{ background: transparent; spacing: 8px; }}
QCheckBox::indicator {{ width: 14px; height: 14px; border: 1px solid #626872;
    border-radius: 3px; background: {RAISED}; }}
QCheckBox::indicator:checked {{ background: {ACCENT}; border-color: {ACCENT}; }}
QProgressBar {{ background: {RAISED}; border: 0; border-radius: 4px; height: 10px;
    text-align: center; font-size: 10px; }}
QProgressBar::chunk {{ background: {ACCENT}; border-radius: 4px; }}
QSlider::groove:horizontal {{ height: 4px; background: {BORDER}; }}
QSlider::handle:horizontal {{ width: 14px; margin: -5px 0; background: {ACCENT};
    border-radius: 7px; }}
QSlider::handle:horizontal:disabled {{ background: #3a434e; }}
QToolTip {{ background: {RAISED}; color: {TEXT}; border: 1px solid {BORDER}; }}
"""
