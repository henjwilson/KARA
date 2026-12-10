"""Vision workflows that need no robot: table calibration, a dry-run seek,
what a stalled camera must not do, and calibration profiles."""

from __future__ import annotations

import csv
import json
import threading
from datetime import datetime, timedelta

import numpy as np
from conftest import wait_for
from PySide6.QtCore import QPoint, Qt
from PySide6.QtWidgets import QCheckBox

from core.calibration import CSV_HEADER, append_rows
from core.drop_calibration import Phase
from core.settings import SettingsStore
from core.station import Station
from drop_pairs import current_pairs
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

    # With nothing left to pick, seek ends by itself.
    wait_for(lambda: not station.state().seeking and not station.state().busy, 10, qtbot,
             "seek to end once the table is clear")
    ended = [line for line in logs() if line.startswith("No blocks left to pick")]
    assert len(ended) == 1, ended
    assert f"{station.state().picked} picked" in ended[0]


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
    # Earlier rows are untouched; an older header only gains the newer columns.
    assert rows[0].startswith(old_rows[0])
    assert rows[1:len(old_rows)] == old_rows[1:]
    added = [row.split(",") for row in rows[len(old_rows):]]
    assert [row[7] for row in added] == ["camera", "camera"]
    # The table points under the two yellow blocks drawn at (200, -100) and (180, 150).
    found = sorted((float(row[1]), float(row[2])) for row in added)
    for (x, y), (want_x, want_y) in zip(found, [(180.0, 150.0), (200.0, -100.0)], strict=True):
        assert abs(x - want_x) < 3 and abs(y - want_y) < 3


def plan_with_m_m(window, station, qtbot) -> tuple[str, ...]:
    """Press M twice and wait for the plan; nothing moves."""
    qtbot.keyClick(window.camera, Qt.Key.Key_M)
    qtbot.keyClick(window.camera, Qt.Key.Key_M)
    wait_for(lambda: station.state().drop.phase in (Phase.READY, Phase.FAILED), 60, qtbot,
             "the drop calibration plan")
    plan = station.state().drop.plan
    station.reset_drop_calibration()
    assert plan, station.state().drop.message
    return plan


def correction_pairs(station, qtbot, profile: str) -> str:
    """The correction message seek gets once ``profile`` has loaded."""
    wait_for(lambda: f"Profile '{profile}'" in station.state().vision.correction_message
             and station.state().profile.name == profile, 10, qtbot, f"{profile} to load")
    return station.state().vision.correction_message


def test_calibration_profiles_keep_drop_measurements_apart(window, vision_ready, store,
                                                           data_paths, qtbot):
    station = vision_ready
    default_log = data_paths.coords_csv.read_bytes()
    stored_before = station.state().calibration.stored_pairs
    default = station.state().calibration
    default_pairs = default.current_pairs + default.carried_pairs
    assert default.carried_pairs > 0 and stored_before > 0
    assert station.state().vision.correction_ok
    assert station.set_setting("drop.points", 3) == ""
    window.navigation.select("Cal. Drop")
    combo = window.pages[CATEGORIES.index("Cal. Drop")].profile
    default_plan = plan_with_m_m(window, station, qtbot)

    # A new profile starts with nothing: no drops logged, and none of Default's
    # pairs, logged or stored in the table calibration, reach seek.
    for bad in ("", "  ", "Default", "default", "../up", "a/b", ".hidden", "x" * 49):
        station.create_drop_profile(bad)
    assert station.state().profile.names == ("Default",)
    station.create_drop_profile(" Bench ")
    profile_dir = data_paths.drop_profiles / "Bench"
    assert (profile_dir / "drops.csv").is_file()
    message = correction_pairs(station, qtbot, "Bench")
    assert not station.state().vision.correction_ok and "Found 0" in message
    wait_for(lambda: station.state().profile.drops == 0
             and station.state().calibration.carried_pairs == 0, 5, qtbot)
    assert station.state().calibration.current_pairs == 0
    wait_for(lambda: combo.currentText() == "Bench" and combo.count() == 2, 5, qtbot)
    assert plan_with_m_m(window, station, qtbot) != default_plan
    station.create_drop_profile("bench")
    assert station.state().profile.names == ("Default", "Bench")

    # Measurements logged to Bench are its own: M M then skips what they cover,
    # and seek fits only them. Default's log rows are copied in, retimed to
    # the current table map, as if they had been measured with Bench active.
    calibration = json.loads(data_paths.calibration.read_text())
    since = datetime.fromisoformat(calibration["created_utc"])
    with data_paths.coords_csv.open(newline="") as stream:
        rows = [r for r in csv.DictReader(stream) if r["level"] not in (None, "")]
    stamps = {stamp: (since + timedelta(seconds=n + 1)).isoformat()
              for n, stamp in enumerate(dict.fromkeys(r["timestamp"] for r in rows))}
    assert append_rows(profile_dir / "drops.csv",
                       [(stamps[r["timestamp"]], *[r.get(k) or "" for k in CSV_HEADER[1:]])
                        for r in rows])
    bench_pairs = len(current_pairs(calibration, profile_dir / "drops.csv"))
    drops = sum(r["source"] == "robot" for r in rows)
    assert bench_pairs >= 6
    station.reload()
    wait_for(lambda: f"from {bench_pairs} pairs" in station.state().vision.correction_message,
             10, qtbot, "Bench's correction")
    # Rows without a top-face pixel, taken with this calibration, are reprojected
    # through its own camera; none counts as measured.
    assert (f"0 measured, {bench_pairs} reconstructed from their camera, 0 estimated"
            in station.state().vision.correction_message)
    assert station.state().calibration.current_pairs == bench_pairs
    assert station.state().calibration.carried_pairs == 0
    assert station.state().profile.drops == drops
    assert plan_with_m_m(window, station, qtbot) == default_plan

    # Recalibrating the table with Bench active stores each profile's pairs
    # with that profile; neither picks up the other's.
    qtbot.keyClick(window.camera, Qt.Key.Key_T)
    qtbot.keyClick(window.camera, Qt.Key.Key_T)
    wait_for(lambda: json.loads(data_paths.calibration.read_text())["created_utc"]
             != calibration["created_utc"], 15, qtbot, "the new calibration")
    wait_for(lambda: station.state().calibration.carried_pairs == bench_pairs, 10, qtbot)
    stored = json.loads((profile_dir / "drop_sets.json").read_text())[0]
    assert len(stored["pairs"]) == bench_pairs
    # The set keeps the camera it was measured with, so after the map changes its
    # pixels are still reconstructed from that camera rather than estimated.
    assert stored["calibration_snapshot"]["created_utc"] == calibration["created_utc"]
    assert (f"from {bench_pairs} pairs (top-face pixels: 0 measured, {bench_pairs} "
            "reconstructed" in correction_pairs(station, qtbot, "Bench"))

    # The choice survives a restart.
    assert SettingsStore(store.path).get("drop.profile") == "Bench"
    restarted = Station(SettingsStore(store.path), data_paths)
    assert restarted.state().profile.name == "Bench"
    assert restarted.state().calibration.carried_pairs == bench_pairs

    combo.setCurrentText("Default")
    combo.activated.emit(combo.currentIndex())
    assert f"from {default_pairs} pairs" in correction_pairs(station, qtbot, "Default")
    info = station.state().calibration
    assert (info.stored_pairs, info.carried_pairs) == (stored_before + default.current_pairs,
                                                       default_pairs)

    # Rename keeps the measurements; Default can be neither renamed nor deleted.
    station.rename_drop_profile("Nope")
    station.delete_drop_profile()
    assert station.state().profile.names == ("Default", "Bench")
    station.select_drop_profile("Bench")
    station.rename_drop_profile("Bench 2")
    wait_for(lambda: station.state().profile.name == "Bench 2"
             and station.state().profile.drops == drops, 5, qtbot)
    wait_for(lambda: combo.currentText() == "Bench 2", 5, qtbot, "the page to follow")
    assert not profile_dir.exists()
    assert SettingsStore(store.path).get("drop.profile") == "Bench 2"
    station.delete_drop_profile()
    assert f"from {default_pairs} pairs" in correction_pairs(station, qtbot, "Default")
    assert station.state().profile.names == ("Default",)
    assert not any(data_paths.drop_profiles.iterdir())
    assert data_paths.coords_csv.read_bytes() == default_log
