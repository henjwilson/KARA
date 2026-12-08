"""Fixtures: the real station and window, offscreen, fed a synthetic camera
frame, with private copies of the calibration data and settings.

No test can move a real arm. Every parol6 server started from the tests
inherits PAROL6_FAKE_SERIAL=1 (the simulator, which never opens a serial
port) and listens on a free port picked here, never on parol6's default 5001
where a real arm's server would be, with a status broadcast channel of its
own. The simulator fixture also refuses to run unless the server it reaches
reports itself as the simulator.
"""

from __future__ import annotations

import os
import shutil
import socket
import sys
import threading
import time
from pathlib import Path


def _unused_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


os.environ["QT_QPA_PLATFORM"] = "offscreen"
os.environ["PAROL6_FAKE_SERIAL"] = "1"
# Clients track their commands through the status broadcast, so the test
# server gets a channel of its own: no other parol6 server on this machine
# can be heard by the tests, nor the tests by it.
os.environ["PAROL6_MCAST_PORT"] = str(_unused_udp_port())

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

import pytest  # noqa: E402
from parol6 import RobotClient  # noqa: E402
from PySide6.QtCore import QEvent  # noqa: E402

from core import log as station_log  # noqa: E402
from core.robot import ServerControl  # noqa: E402
from core.settings import ConnectionSettings, DataPaths, SettingsStore  # noqa: E402
from core.station import Station  # noqa: E402
from gui.layout import MainWindow  # noqa: E402
from gui.theme import STYLESHEET  # noqa: E402
from scene import BLOCKS, StillCameraFactory, render  # noqa: E402

DATA_FILES = {"calibration": REPO / "OpenCV" / "table_calibration.json",
              "reach_map": REPO / "OpenCV" / "reach_map.npz",
              "coords_csv": REPO / "programs" / "cartesian_coords.csv"}
SERVER_START_TIMEOUT_S = 90.0
CONNECT_TIMEOUT_S = 15.0


def free_port() -> int:
    """A UDP port nothing listens on, never parol6's default."""
    while True:
        port = _unused_udp_port()
        if port != ConnectionSettings().port:
            return port


def wait_for(condition, timeout: float = 10.0, qtbot=None, message: str = "") -> None:
    """Poll ``condition`` (processing Qt events if ``qtbot`` is given)."""
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > deadline:
            raise AssertionError(f"timed out after {timeout:g} s: {message or condition}")
        if qtbot is not None:
            qtbot.wait(20)
        else:
            time.sleep(0.02)


@pytest.fixture(scope="session")
def log_buffer():
    return station_log.setup(capture_prints=False)


@pytest.fixture
def logs(log_buffer):
    """The text of every record logged since the test began."""
    lines = log_buffer.since(0)
    start = lines[-1].seq if lines else 0
    return lambda: [line.text for line in log_buffer.since(start)]


@pytest.fixture
def data_paths(tmp_path) -> DataPaths:
    """Copies of the real calibration, reach map and coordinate log, and an
    empty folder for calibration profiles."""
    copies = {}
    for name, source in DATA_FILES.items():
        copies[name] = tmp_path / source.name
        shutil.copy2(source, copies[name])
    return DataPaths(snapshots=tmp_path / "snapshots", drop_profiles=tmp_path / "drop_profiles",
                     **copies)


@pytest.fixture
def store(tmp_path, monkeypatch) -> SettingsStore:
    monkeypatch.setenv("KARA_SETTINGS", str(tmp_path / "settings.json"))
    store = SettingsStore()
    store.settings.connection.auto_connect = False
    store.settings.connection.port = free_port()
    return store


@pytest.fixture(scope="session")
def table_frame():
    return render(DATA_FILES["calibration"], BLOCKS)


@pytest.fixture
def cameras(table_frame) -> StillCameraFactory:
    return StillCameraFactory(table_frame)


@pytest.fixture
def station(store, data_paths, cameras, log_buffer):
    station = Station(store, data_paths, open_camera=cameras, camera_controls=False)
    station.start()
    yield station
    station.close()


@pytest.fixture
def window(qapp, qtbot, station, log_buffer):
    qapp.setStyleSheet(STYLESHEET)
    window = MainWindow(station, log_buffer)
    window.show()
    qtbot.waitExposed(window)
    window.activateWindow()
    yield window
    station.close()
    window.close()
    # A closed window's timers still run; delete it so it can't load later tests.
    window.deleteLater()
    qapp.sendPostedEvents(None, QEvent.Type.DeferredDelete)


@pytest.fixture
def vision_ready(station, qtbot):
    """The station once the saved calibration, drop pairs and reach map are
    loaded and the three blocks are tracked steadily."""
    wait_for(lambda: len(station.state().vision.blocks) == len(BLOCKS)
             and all(block.steady for block in station.state().vision.blocks),
             timeout=20, qtbot=qtbot, message="the blocks to be tracked")
    return station


@pytest.fixture(scope="session")
def simulator():
    """A parol6 controller in simulator mode on a private port, for the session."""
    connection = ConnectionSettings(port=free_port(), simulator=True, auto_connect=False)
    server = ServerControl()
    ready = threading.Event()
    server.start(connection, on_ready=ready.set)
    if not ready.wait(SERVER_START_TIMEOUT_S) or not server.running:
        pytest.fail("The parol6 simulator did not start.")
    client = RobotClient(host=connection.host, port=connection.port)
    try:
        if not client.is_simulator():
            server.stop()
            pytest.exit("The test controller is not the simulator; refusing to run robot tests.")
    finally:
        client.close()
    yield connection
    server.stop()


@pytest.fixture
def sim_station(simulator, store, station, qtbot):
    """The station, connected to the simulator; motion still locked."""
    assert station.set_setting("connection.port", simulator.port) == ""
    station.connect()
    wait_for(lambda: station.worker.connected, CONNECT_TIMEOUT_S, qtbot, "connecting")
    if not station.worker.control.is_simulator():
        pytest.exit("Connected to a controller that is not the simulator; stopping.")
    wait_for(lambda: station.state().robot.pose is not None, 5, qtbot, "the first status")
    return station
