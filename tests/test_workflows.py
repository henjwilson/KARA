"""Vision workflows that need no robot: table calibration, a dry-run seek,
and what a stalled camera must not do."""

from __future__ import annotations

import json
import threading

import numpy as np
from conftest import wait_for
from PySide6.QtCore import QPoint, Qt
from PySide6.QtWidgets import QCheckBox

from core.station import Station
from gui.navigation import CATEGORIES
from scene import FRAME_PERIOD_S


class StalledCamera:
    """Delivers a few frames, then blocks in read() as a hung USB camera does."""

    def __init__(self, frame: np.ndarray, frames: int) -> None:
        self.frame = frame
        self.left = frames
        self.unstall = threading.Event()

    def isOpened(self) -> bool:  # noqa: N802
        return True

    def read(self):
        if self.left > 0:
            self.left -= 1
            self.unstall.wait(FRAME_PERIOD_S)
            return True, self.frame.copy()
        self.unstall.wait()
        return False, None

    def release(self) -> None:
        self.unstall.set()


def test_recalibrating_the_table_keeps_the_drop_pairs(window, vision_ready, data_paths, qtbot):
    station = vision_ready
    before = json.loads(data_paths.calibration.read_text())
    info = station.state().calibration
    pairs = info.carried_pairs + info.current_pairs
    assert pairs > 0

    qtbot.keyClick(window.camera, Qt.Key.Key_T)
    assert "PRESS T AGAIN" in window.station.state().mode
    assert not station.state().table_calibrating
    qtbot.keyClick(window.camera, Qt.Key.Key_T)
    assert station.state().table_calibrating
    wait_for(lambda: json.loads(data_paths.calibration.read_text())["created_utc"]
             != before["created_utc"], 15, qtbot, "the new calibration")
    assert not station.state().table_calibrating

    # Every pair logged against the old calibration carries over to the new one.
    wait_for(lambda: station.state().calibration.carried_pairs == pairs, 5, qtbot)
    assert station.state().calibration.current_pairs == 0
    wait_for(lambda: station.state().vision.correction_ok
             and str(pairs) in station.state().vision.correction_message, 10, qtbot)
    assert station.state().vision.calibration_ok


def test_dry_run_seek_plans_every_block_without_a_robot(window, vision_ready, qtbot, logs):
    station = vision_ready
    page = window.pages[CATEGORIES.index("Seek/Pick")]
    dry_run = next(box for box in page.findChildren(QCheckBox)
                   if box.text().startswith("Dry run"))
    window.navigation.select("Seek/Pick")
    qtbot.mouseClick(dry_run, Qt.MouseButton.LeftButton, pos=QPoint(6, dry_run.height() // 2))
    assert station.settings.seek.dry_run

    qtbot.keyClick(window.camera, Qt.Key.Key_X)
    wait_for(lambda: station.state().seeking, 5, qtbot, "seek to start")
    wait_for(lambda: station.state().picked + station.state().unreachable == 3, 30, qtbot,
             "all three blocks to be planned")
    plans = [line for line in logs() if line.startswith("Dry run: would pick")]
    assert len(plans) == station.state().picked >= 2
    assert {"yellow", "red"} <= {line.split()[4] for line in plans}
    assert not station.worker.connected

    qtbot.keyClick(window.camera, Qt.Key.Key_X)
    wait_for(lambda: not station.state().seeking and not station.state().busy, 5, qtbot)


def test_a_stalled_camera_cannot_finish_a_calibration(store, data_paths, table_frame, qtbot):
    stalled = StalledCamera(table_frame, frames=2)
    station = Station(store, data_paths, open_camera=lambda *_: stalled, camera_controls=False)
    station.start()
    try:
        wait_for(lambda: station.latest_view()[0] == 2, 5, qtbot,
                 "both frames to be processed")
        before = data_paths.calibration.read_bytes()
        station.key_press("t")
        station.key_press("t")
        assert station.state().table_calibrating
        # A calibration averages 15 frames; one stale frame must not stand in for them.
        qtbot.wait(4000)
        assert station.state().table_calibrating and station.state().table_progress == 0
        assert data_paths.calibration.read_bytes() == before
    finally:
        stalled.release()
        station.close()


def test_y_logs_where_the_yellow_blocks_are(window, vision_ready, data_paths, qtbot):
    old_rows = data_paths.coords_csv.read_text(encoding="utf-8").splitlines()
    qtbot.keyClick(window.camera, Qt.Key.Key_Y)
    rows = data_paths.coords_csv.read_text(encoding="utf-8").splitlines()
    assert rows[:len(old_rows)] == old_rows
    added = [row.split(",") for row in rows[len(old_rows):]]
    assert [row[7] for row in added] == ["camera", "camera"]
    # The table points under the two yellow blocks drawn at (200, -100) and (180, 150).
    found = sorted((float(row[1]), float(row[2])) for row in added)
    for (x, y), (want_x, want_y) in zip(found, [(180.0, 150.0), (200.0, -100.0)], strict=True):
        assert abs(x - want_x) < 3 and abs(y - want_y) < 3
