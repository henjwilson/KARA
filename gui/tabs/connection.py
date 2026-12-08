"""Connection: the parol6 server, the link to the arm, and the motion interlock."""

from __future__ import annotations

import logging
import platform
import sys
from importlib import metadata

import cv2
import PySide6
from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import QCheckBox, QComboBox, QHBoxLayout, QLineEdit

from core.state import StationState
from gui.tabs import (
    Page,
    SettingCheck,
    SettingInt,
    add_row,
    add_wide,
    button,
    dot,
    label,
    set_text,
)

log = logging.getLogger(__name__)

AUTO_PORT = "auto"
# Wide enough for a macOS port name such as /dev/cu.usbmodem3075384934331.
PORT_CHARACTERS = 32


def serial_ports() -> list[str]:
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return sorted(port.device for port in list_ports.comports())


def version(package: str) -> str:
    try:
        return metadata.version(package)
    except metadata.PackageNotFoundError:
        return "not installed"


class SettingText(QLineEdit):
    def __init__(self, station, key: str) -> None:
        super().__init__()
        self.station, self.key = station, key
        self.sync()
        self.editingFinished.connect(self._changed)

    def sync(self) -> None:
        value = self.station.store.get(self.key)
        if not self.hasFocus() and self.text() != value:
            self.setText(value)

    def _changed(self) -> None:
        if self.station.set_setting(self.key, self.text().strip()):
            self.setText(self.station.store.get(self.key))


class ConnectionPage(Page):
    title = "Connection"

    def __init__(self, station) -> None:
        super().__init__(station)
        grid = self.section("parol6 server")
        self.server = label()
        add_wide(grid, self.server, 0)
        row = QHBoxLayout()
        self.start_server = button("Start server", station.start_server,
                                   "Starts parol6 for this app; it doesn't home or move")
        self.stop_server = button("Stop server", station.stop_server,
                                  "Disconnects, then stops the server started here")
        row.addWidget(self.start_server)
        row.addWidget(self.stop_server)
        row.addStretch()
        add_wide(grid, row, 1)
        add_row(grid, "Host", self.bind(SettingText(station, "connection.host")))
        add_row(grid, "Port", self.bind(SettingInt(station, "connection.port")))
        add_wide(grid, self.bind(SettingCheck(station, "connection.simulator",
                                              "Simulator (no hardware)")))
        self.port = QComboBox()
        self.port.setEditable(True)
        self.port.setMinimumContentsLength(PORT_CHARACTERS)
        self.port.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.port.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.port.currentTextChanged.connect(self._port_changed)
        self._fill_ports()
        add_row(grid, "Serial port", self.port,
                button("Refresh", self._fill_ports),
                tip="The arm's USB serial port, used when the server starts; auto leaves "
                    "it to parol6 (PAROL6_COM_PORT or ~/.parol6/com_port.txt)")
        grid.addWidget(button("Send port to running server", self._send_port,
                              "Asks a server that has no arm link to connect on this port"),
                       grid.rowCount(), 1)

        grid = self.section("Robot")
        self.robot = label()
        add_wide(grid, self.robot, 0)
        row = QHBoxLayout()
        self.connect = button("Connect", station.connect)
        self.disconnect = button("Disconnect", station.disconnect)
        row.addWidget(self.connect)
        row.addWidget(self.disconnect)
        row.addStretch()
        add_wide(grid, row, 1)
        add_wide(grid, self.bind(SettingCheck(station, "connection.auto_connect",
                                              "Connect at launch and when the server starts")), 2)

        grid = self.section("Motion interlock")
        self.motion = QCheckBox("Allow motion")
        self.motion.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.motion.toggled.connect(station.set_motion_enabled)
        grid.addWidget(self.motion, 0, 0)
        add_wide(grid, label("Motion starts locked at every launch: nothing moves until it is "
                             "allowed here or in the footer. Locking it stops the arm. The "
                             "software STOP is not an emergency stop; keep the hardware "
                             "E-stop within reach.", "muted"), 1)
        self.activity = label(name="value")
        add_wide(grid, self.activity, 2)

        grid = self.section("Connection Configuration · environment", advanced=True)
        paths = station.paths
        add_wide(grid, label(
            f"Python {sys.version.split()[0]} on {platform.system()} {platform.machine()}   "
            f"PySide6 {PySide6.__version__}   OpenCV {cv2.__version__}   "
            f"parol6 {version('parol6')}\n"
            f"Settings: {station.store.path}\n"
            f"Calibration: {paths.calibration}\nCoordinates: {paths.coords_csv}\n"
            f"Calibration profiles: {paths.drop_profiles}\n"
            f"Reach map: {paths.reach_map}\nSnapshots: {paths.snapshots}", "muted"), 0)
        self.finish()

    def _fill_ports(self) -> None:
        current = self.station.settings.connection.serial_port
        with QSignalBlocker(self.port):
            self.port.clear()
            self.port.addItem(AUTO_PORT)
            self.port.addItems(serial_ports())
            if current:
                if self.port.findText(current) < 0:
                    self.port.addItem(current)
                self.port.setCurrentText(current)

    def _port_changed(self, text: str) -> None:
        self.station.set_setting("connection.serial_port",
                                 "" if text == AUTO_PORT else text.strip())

    def _send_port(self) -> None:
        port = self.station.settings.connection.serial_port
        if not port:
            log.warning("Choose the arm's serial port first.")
            return
        self.station.connect_serial(port)

    def show_state(self, state: StationState) -> None:
        robot = state.robot
        server = {"running": "started here", "external": "started elsewhere",
                  "starting": "starting...", "failed": "failed to start",
                  "stopped": "not started here"}.get(state.server, state.server)
        set_text(self.server, f"{dot(robot.server_reachable)} Server "
                 f"{'answering' if robot.server_reachable else 'not answering'} ({server})")
        self.start_server.setEnabled(state.server not in ("starting", "running")
                                     and not robot.server_reachable)
        self.stop_server.setEnabled(state.server == "running" and not state.busy)
        hardware = robot.hardware_connected
        estop = robot.estop_pressed
        lines = [f"{dot(state.connected)} {'Connected' if state.connected else 'Not connected'}"
                 + ("" if not state.connected else
                    f", {'responding' if robot.responding else 'NOT RESPONDING'}")]
        if state.connected:
            lines.append(f"{dot(hardware)} Arm link: " + {True: "serial connected",
                                                         False: "no hardware link",
                                                         None: "unknown"}[hardware]
                         + ("  (simulator)" if robot.simulator else ""))
            lines.append(f"{dot(None if estop is None else not estop)} Hardware E-stop input: "
                         + {True: "PRESSED", False: "released", None: "unknown"}[estop])
            if robot.error:
                lines.append(f"{dot(False)} Controller error: {robot.error}")
        set_text(self.robot, "<br>".join(lines))
        self.connect.setEnabled(not state.connected and not state.busy)
        self.disconnect.setEnabled(state.connected and not state.busy)
        with QSignalBlocker(self.motion):
            self.motion.setChecked(state.motion_enabled)
        self.motion.setEnabled(state.connected)
        job = state.job or "idle"
        controller = robot.activity.lower() if robot.activity else "-"
        set_text(self.activity, f"Worker: {job}   Controller: {controller}"
                 + (f" ({robot.command})" if robot.command else ""))
