"""The station window: console | camera over settings | categories, with
the always-available STOP in the footer.

Keys typed anywhere in the window drive the station unless a text box has
the keyboard. Space is STOP everywhere in the app, dialogs included. When
the window loses the keyboard every held key is let go.
"""

from __future__ import annotations

from PySide6.QtCore import QEvent, QObject, QSize, Qt, QTimer
from PySide6.QtGui import QColor, QIcon, QKeyEvent, QPainter, QPainterPath, QPen, QPixmap
from PySide6.QtWidgets import (
    QAbstractSpinBox,
    QApplication,
    QComboBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSplitter,
    QStackedWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from core.drop_calibration import RUNNING_PHASES, Phase
from core.log import LogBuffer
from core.state import StationState
from core.station import Station
from gui.camera_panel import CameraView
from gui.console_panel import ConsolePanel
from gui.navigation import CATEGORIES, Navigation
from gui.tabs import Page, confirm, dot, set_text
from gui.tabs.calibrate import CalibratePage
from gui.tabs.calibrate_drop import CalibrateDropPage
from gui.tabs.camera import CameraPage
from gui.tabs.connection import ConnectionPage
from gui.tabs.detection import DetectionPage
from gui.tabs.main_controls import MainPage
from gui.tabs.seek_pickup import SeekPage
from gui.tabs.workspace import WorkspacePage

REFRESH_MS = 100
STOP_TIP = ("Software stop: halts the arm where it is and ends every workflow. It is not an "
            "emergency stop; in an emergency use the hardware E-stop.")
KEY_NAMES = {
    Qt.Key.Key_Space: "space", Qt.Key.Key_Return: "enter", Qt.Key.Key_Enter: "enter",
    Qt.Key.Key_Escape: "esc", Qt.Key.Key_BracketLeft: "[", Qt.Key.Key_BracketRight: "]",
    Qt.Key.Key_Minus: "-", Qt.Key.Key_Equal: "=",
}
KEY_NAMES = {key.value: name for key, name in KEY_NAMES.items()}
COMMAND_MODIFIERS = (Qt.KeyboardModifier.ControlModifier | Qt.KeyboardModifier.MetaModifier
                     | Qt.KeyboardModifier.AltModifier)


def sidebar_chevron(direction: int) -> QIcon:
    """Return a high-contrast chevron icon independent of native icon colors."""
    pixmap = QPixmap(16, 16)
    pixmap.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    pen = QPen(QColor("#E8EAED"), 2.2, Qt.PenStyle.SolidLine,
               Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)
    painter.setPen(pen)
    path = QPainterPath()
    if direction < 0:
        path.moveTo(10, 2.5)
        path.lineTo(4.5, 8)
        path.lineTo(10, 13.5)
    else:
        path.moveTo(6, 2.5)
        path.lineTo(11.5, 8)
        path.lineTo(6, 13.5)
    painter.drawPath(path)
    painter.end()
    return QIcon(pixmap)


def key_name(event: QKeyEvent) -> str | None:
    key = event.key()
    if Qt.Key.Key_A.value <= key <= Qt.Key.Key_Z.value:
        return chr(key).lower()
    if Qt.Key.Key_0.value <= key <= Qt.Key.Key_9.value:
        return chr(key)
    return KEY_NAMES.get(key)


def takes_typing(widget: QWidget | None) -> bool:
    """True if ``widget`` is somewhere to type, so keys belong to it."""
    if isinstance(widget, (QLineEdit, QAbstractSpinBox)):
        return not widget.isReadOnly()
    if isinstance(widget, (QPlainTextEdit, QTextEdit)):
        return not widget.isReadOnly()
    if isinstance(widget, QComboBox):
        return widget.isEditable()
    return False


class MainWindow(QMainWindow):
    def __init__(self, station: Station, log_buffer: LogBuffer) -> None:
        super().__init__()
        self.station = station
        self.setWindowTitle("KARA")
        self.resize(1440, 900)
        self.setMinimumSize(980, 620)
        self._expanded: tuple[bool, bool, bool] | None = None
        self._last_phase = station.drop_cal.phase

        wordmark = QLabel("KARA")
        wordmark.setObjectName("wordmark")
        wordmark.setAlignment(Qt.AlignmentFlag.AlignCenter)
        header = QFrame()
        header.setObjectName("header")
        header.setMinimumHeight(44)
        row = QHBoxLayout(header)
        # Qt centers the text line box, whose font ascender makes the visible
        # wordmark sit optically high. A small top inset centers the glyphs.
        row.setContentsMargins(8, 10, 8, 0)
        row.addStretch()
        row.addWidget(wordmark)
        row.addStretch()

        self.console = ConsolePanel(log_buffer)
        self.console.setObjectName("consolePanel")
        self.console.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.camera = CameraView(station)
        self.camera.double_clicked.connect(self.toggle_expanded)
        camera_frame = QFrame()
        camera_frame.setObjectName("cameraViewport")
        camera_frame.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        camera_layout = QVBoxLayout(camera_frame)
        camera_layout.setContentsMargins(0, 0, 0, 0)
        camera_layout.setSpacing(0)
        camera_layout.addWidget(self.camera)
        self.pages: list[Page] = [
            CameraPage(station, self.toggle_expanded), MainPage(station), SeekPage(station),
            CalibratePage(station), CalibrateDropPage(station), DetectionPage(station),
            WorkspacePage(station), ConnectionPage(station)]
        self.stack = QStackedWidget()
        for page in self.pages:
            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
            scroll.setWidget(page)
            self.stack.addWidget(scroll)
        self.center = QSplitter(Qt.Orientation.Vertical)
        self.center.addWidget(camera_frame)
        self.center.addWidget(self.stack)
        self.center.setChildrenCollapsible(False)
        self.center.setHandleWidth(24)
        self.center.setStretchFactor(0, 3)
        self.center.setStretchFactor(1, 2)
        self.center.setSizes([540, 320])
        self.workspace = QFrame()
        self.workspace.setObjectName("workspace")
        self.workspace.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.workspace.installEventFilter(self)
        workspace_layout = QVBoxLayout(self.workspace)
        workspace_layout.setContentsMargins(20, 16, 20, 16)
        workspace_layout.setSpacing(0)
        workspace_layout.addWidget(self.center)
        self.console_float = QPushButton(self.workspace)
        self.console_float.setObjectName("floatingSidebarToggle")
        self.console_float.setIcon(sidebar_chevron(1))
        self.console_float.setIconSize(QSize(16, 16))
        self.console_float.setToolTip("Open console")
        self.console_float.clicked.connect(self._toggle_console)
        self.menu_float = QPushButton(self.workspace)
        self.menu_float.setObjectName("floatingSidebarToggle")
        self.menu_float.setIcon(sidebar_chevron(-1))
        self.menu_float.setIconSize(QSize(16, 16))
        self.menu_float.setToolTip("Open categories")
        self.menu_float.clicked.connect(self._toggle_navigation)
        self.navigation = Navigation()
        self.navigation.category_changed.connect(self.stack.setCurrentIndex)
        self.menu_toggle = QPushButton()
        self.menu_toggle.setObjectName("sidebarToggle")
        self.menu_toggle.setIcon(sidebar_chevron(1))
        self.menu_toggle.setIconSize(QSize(16, 16))
        self.menu_toggle.setToolTip("Collapse or expand categories")
        self.menu_toggle.setFixedWidth(34)
        self.menu_toggle.setCheckable(True)
        self.menu_toggle.setChecked(True)
        nav_header = QHBoxLayout()
        nav_header.setContentsMargins(8, 4, 4, 4)
        nav_header.addWidget(self.menu_toggle)
        nav_header.addStretch()
        nav_pane = QWidget()
        nav_pane.setObjectName("menuPanel")
        nav_pane.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        nav_layout = QVBoxLayout(nav_pane)
        nav_layout.setContentsMargins(0, 0, 0, 0)
        nav_layout.setSpacing(0)
        nav_layout.addLayout(nav_header)
        nav_layout.addWidget(self.navigation, 1)
        self.nav_pane = nav_pane
        self.body = QSplitter(Qt.Orientation.Horizontal)
        for widget in (self.console, self.workspace, self.nav_pane):
            self.body.addWidget(widget)
        self.body.setContentsMargins(10, 10, 10, 10)
        self.body.setChildrenCollapsible(False)
        self.body.setHandleWidth(10)
        self.body.setStretchFactor(1, 1)
        self.console.setMinimumWidth(36)
        self.console.setMaximumWidth(700)
        self.navigation.setMinimumWidth(0)
        self.nav_pane.setMinimumWidth(36)
        self.body.setSizes([0, 1240, 184])
        self._console_width = 240
        self._nav_width = 184
        self.console_toggle = self.console.toggle
        self.console_toggle.setIcon(sidebar_chevron(-1))
        self.console_toggle.setIconSize(QSize(16, 16))
        self.console_toggle.setCheckable(True)
        self.console_toggle.setChecked(False)
        self.console.toggle.clicked.connect(self._toggle_console)
        self.menu_toggle.clicked.connect(self._toggle_navigation)
        self.console.set_collapsed(True)
        self.console.hide()
        self._sync_floating_buttons()

        self.connection = QLabel()
        self.mode = QLabel()
        self.mode.setObjectName("mode")
        self.job = QLabel()
        self.job.setObjectName("muted")
        self.motion = QPushButton()
        self.motion.setObjectName("motion")
        self.motion.setCheckable(True)
        self.motion.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.motion.setToolTip("Motion interlock: nothing moves while it is locked")
        self.motion.clicked.connect(station.set_motion_enabled)
        self.end = QPushButton("End workflow")
        self.end.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.end.setToolTip("Ends the running workflow gracefully: the step under way finishes")
        self.end.clicked.connect(self.end_workflow)
        self.stop = QPushButton("STOP ROBOT  (Space)")
        self.stop.setObjectName("stop")
        self.stop.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.stop.setToolTip(STOP_TIP)
        self.stop.clicked.connect(station.stop)
        stop_note = QLabel("software stop,\nnot an E-stop")
        stop_note.setObjectName("muted")
        footer = QFrame()
        footer.setObjectName("footer")
        row = QHBoxLayout(footer)
        row.setContentsMargins(16, 6, 16, 6)
        row.setSpacing(12)
        row.addWidget(self.connection)
        row.addWidget(self.mode, 1)
        row.addWidget(self.job)
        row.addWidget(self.motion)
        row.addWidget(self.end)
        row.addWidget(stop_note)
        row.addWidget(self.stop)

        central = QWidget()
        central.setObjectName("applicationRoot")
        column = QVBoxLayout(central)
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(0)
        column.addWidget(header)
        column.addWidget(self.body, 1)
        column.addWidget(footer)
        self.setCentralWidget(central)

        QApplication.instance().installEventFilter(self)
        QApplication.instance().applicationStateChanged.connect(self._application_state)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.refresh)
        self._timer.start(REFRESH_MS)
        self.refresh()
        self.camera.setFocus()

    def _toggle_console(self) -> None:
        sizes = self.body.sizes()
        if self.console.isVisible():
            self._console_width = max(180, sizes[0])
            self.console.hide()
            self.console.setMinimumWidth(36)
            self.console_float.show()
            self.body.setSizes([0, sizes[1] + sizes[0], sizes[2]])
            self.console_toggle.setChecked(False)
        else:
            self.console.setMinimumWidth(300)
            self._console_width = max(300, self._console_width)
            self.console.show()
            self.console.set_collapsed(False)
            self.body.setSizes([self._console_width, max(300, sizes[1] - self._console_width),
                                sizes[2]])
            self.console_float.hide()
            self.console_toggle.setChecked(True)
        self._sync_floating_buttons()

    def _toggle_navigation(self) -> None:
        sizes = self.body.sizes()
        if self.navigation.isVisible():
            self._nav_width = max(150, sizes[2])
            self.nav_pane.hide()
            self.menu_float.show()
            self.body.setSizes([sizes[0], sizes[1] + sizes[2], 0])
            self.menu_toggle.setChecked(False)
        else:
            self.nav_pane.show()
            self.navigation.show()
            self.body.setSizes([sizes[0], max(300, sizes[1] - self._nav_width),
                                self._nav_width])
            self.menu_float.hide()
            self.menu_toggle.setChecked(True)
        self._sync_floating_buttons()

    def _sync_floating_buttons(self) -> None:
        self.console_float.setVisible(not self.console.isVisible())
        self.menu_float.setVisible(not self.nav_pane.isVisible())
        self._position_floating_buttons()

    def _position_floating_buttons(self) -> None:
        self.console_float.move(12, 12)
        self.menu_float.move(self.workspace.width() - self.menu_float.width() - 12, 12)
        self.console_float.raise_()
        self.menu_float.raise_()

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        self._position_floating_buttons()

    @property
    def current_category(self) -> str:
        return CATEGORIES[self.stack.currentIndex()]

    # -- Expanded camera ----------------------------------------------------------------------

    def toggle_expanded(self) -> None:
        """Camera only, and back. The footer, with STOP, stays."""
        if self._expanded is None:
            self._expanded = (self.console.isVisible(), self.nav_pane.isVisible(), True)
            self.console.hide()
            self.nav_pane.hide()
            self.stack.hide()
            self.console_float.hide()
            self.menu_float.hide()
        else:
            console, navigation, _ = self._expanded
            self._expanded = None
            self.console.setVisible(console)
            self.console.set_collapsed(False)
            self.console_toggle.setChecked(console)
            self.nav_pane.show()
            self.navigation.setVisible(navigation)
            self.menu_toggle.setChecked(navigation)
            self.stack.show()
            self._sync_floating_buttons()

    @property
    def expanded(self) -> bool:
        return self._expanded is not None

    # -- Footer and refresh ---------------------------------------------------------------------

    def end_workflow(self) -> None:
        station, state = self.station, self.station.state()
        if state.seeking:
            station.end_seek()
        elif state.drop.phase in RUNNING_PHASES:
            station.finish_drop_calibration()
        elif state.drop.phase == Phase.READY:
            station.reset_drop_calibration()
        elif state.table_calibrating:
            station.cancel_table_calibration()
        elif state.job == "Building reach map":
            station.cancel_job()

    def refresh(self) -> None:
        state = self.station.state()
        robot = state.robot
        if state.connected:
            sim = "  (simulator)" if robot.simulator else ""
            ok = robot.responding
            text = f"{dot(ok)} Robot connected{sim}" if ok else f"{dot(False)} Robot not responding"
        elif robot.server_reachable:
            text = f"{dot(None)} Server up, not connected"
        else:
            text = f"{dot(False)} No robot server"
        camera = state.camera.state
        text += f"   {dot(camera == 'running')} Camera {camera}"
        set_text(self.connection, text)
        set_text(self.mode, state.mode)
        set_text(self.job, f"Job: {state.job}" if state.job else "Idle")
        self.motion.setChecked(state.motion_enabled)
        self.motion.setText("Motion allowed" if state.motion_enabled else "Motion locked")
        self.motion.setEnabled(state.connected)
        self.end.setEnabled(self._workflow(state) != "")
        self.end.setText(self._workflow(state) or "End workflow")
        self.pages[self.stack.currentIndex()].refresh(state)
        phase = state.drop.phase
        if phase == Phase.PLANNING and self._last_phase != Phase.PLANNING:
            self.navigation.select("Cal. Drop")
        self._last_phase = phase

    @staticmethod
    def _workflow(state: StationState) -> str:
        if state.seeking:
            return "End seek"
        if state.drop.phase in RUNNING_PHASES:
            return "Finish after this point"
        if state.drop.phase == Phase.READY:
            return "Discard drop plan"
        if state.table_calibrating:
            return "Cancel calibration"
        if state.job == "Building reach map":
            return "Cancel reach map"
        return ""

    # -- Keys ---------------------------------------------------------------------------------

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:  # noqa: N802
        if watched is self.workspace and event.type() == QEvent.Type.Resize:
            self._position_floating_buttons()
        kind = event.type()
        if kind not in (QEvent.Type.KeyPress, QEvent.Type.KeyRelease):
            return False
        if event.modifiers() & COMMAND_MODIFIERS:
            return False
        name = key_name(event)
        if name is None:
            return False
        if name == "space":
            if kind == QEvent.Type.KeyPress and not event.isAutoRepeat():
                self.station.stop()
            return True
        if not isinstance(watched, QWidget) or watched.window() is not self:
            return False
        focus = QApplication.focusWidget()
        typing = takes_typing(focus)
        if kind == QEvent.Type.KeyRelease:
            if not event.isAutoRepeat():
                self.station.key_release(name)
            return not typing and name != "esc"
        if event.isAutoRepeat():
            return not typing
        if name == "esc":
            self.escape(focus, typing)
            return True
        if typing:
            return False
        self.station.key_press(name)
        return True

    def escape(self, focus: QWidget | None, typing: bool) -> None:
        if typing and focus is not None:
            focus.clearFocus()
            self.camera.setFocus()
        elif self.expanded:
            self.toggle_expanded()
        elif self.station.drop_cal.active:
            self.station.cancel_drop_calibration()
        else:
            self.close()

    def changeEvent(self, event: QEvent) -> None:  # noqa: N802
        if event.type() == QEvent.Type.ActivationChange and not self.isActiveWindow():
            self.station.focus_lost()
        super().changeEvent(event)

    def _application_state(self, state: Qt.ApplicationState) -> None:
        if state != Qt.ApplicationState.ApplicationActive:
            self.station.focus_lost()

    def closeEvent(self, event) -> None:  # noqa: N802
        if self.station.worker.connected and not confirm(
                self, "Quit KARA", "Quit KARA? The arm is stopped and the connection closed."):
            event.ignore()
            return
        QApplication.instance().removeEventFilter(self)
        event.accept()
