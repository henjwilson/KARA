"""Settings validation and persistence, the coordinate log, and the log that
replaces terminal windows."""

from __future__ import annotations

import ast
import csv
import json
import math
import subprocess
import sys

import pytest
from conftest import REPO

from core.calibration import save_pose
from core.settings import RED_DROP_POSE, SettingError, SettingsStore


def test_settings_refuse_unsafe_values_and_keep_good_ones(tmp_path, logs):
    path = tmp_path / "settings.json"
    store = SettingsStore(path)
    for bad in (math.nan, math.inf, -math.inf, 0.0, -0.1, 1.5, True, "0.3", None):
        with pytest.raises(SettingError):
            store.set("jog.speed", bad)
    assert store.get("jog.speed") == 0.15
    for bad in (2.5, 1, 61, math.nan):
        with pytest.raises(SettingError):
            store.set("vision.confirm_frames", bad)
    for bad in (math.nan, 0.0, 10.0, 200.0):
        with pytest.raises(SettingError):
            store.set("seek.safe_height_mm", bad)
    for key, too_fast in (("drop.move_speed", 0.6), ("drop.slow_speed", 0.35)):
        for bad in (math.nan, math.inf, 0.0, -0.1, too_fast, True, "0.1"):
            with pytest.raises(SettingError):
                store.set(key, bad)
    assert (store.get("drop.move_speed"), store.get("drop.slow_speed")) == (0.15, 0.06)
    store.set("drop.slow_speed", 0.1)

    # A drop pose is six finite numbers inside the work box, well above the table.
    good = [250.0, -150.0, 200.0, 180.0, 0.0, 90.0]
    for bad_pose in ([250, -150, 200, 180, 0], [250, -150, 20, 180, 0, 90],
                     [250, -150, math.nan, 180, 0, 90], [250, -150, 200, 270, 0, 90],
                     [250, -150, 200, 180, 0, True], [900, 0, 200, 0, 0, 0]):
        drops = store.get("seek.drops")
        drops["yellow"] = bad_pose
        with pytest.raises(SettingError):
            store.set("seek.drops", drops)
    drops = store.get("seek.drops")
    drops["yellow"] = good
    store.set("seek.drops", drops)
    with pytest.raises(SettingError):
        store.set("seek.colors", ["purple"])
    store.set("seek.colors", ["red", "yellow"])
    store.set("jog.speed", 0.4)

    reloaded = SettingsStore(path)
    assert reloaded.get("jog.speed") == 0.4
    assert reloaded.get("drop.slow_speed") == 0.1
    assert reloaded.get("seek.drops")["yellow"] == good
    assert reloaded.get("seek.drops")["red"] == RED_DROP_POSE
    assert reloaded.get("seek.colors") == ["yellow", "red"]

    # A hand-edited file can't bring in an unsafe value; each one falls back
    # to its default and the rest of the file still applies.
    saved = json.loads(path.read_text())
    saved["jog"]["speed"] = 5.0
    saved["seek"]["safe_height_mm"] = 1.0
    saved["jog"]["accel"] = 0.5
    path.write_text(json.dumps(saved))
    edited = SettingsStore(path)
    assert edited.get("jog.speed") == 0.15 and edited.get("seek.safe_height_mm") == 50.0
    assert edited.get("jog.accel") == 0.5
    assert sum("Ignoring saved setting" in line for line in logs()) == 2
    path.write_text("{not json")
    assert SettingsStore(path).get("jog.accel") == 0.3


def test_saving_a_pose_keeps_an_older_coordinate_log_readable(tmp_path):
    path = tmp_path / "coords.csv"
    path.write_text("timestamp,x_mm,y_mm,z_mm,rx_deg,ry_deg,rz_deg,source\r\n"
                    "2025-01-01T00:00:00,1,2,3,4,5,6,robot", encoding="utf-8")
    assert save_pose(path, [10.0, 20.0, 30.0, 40.0, 50.0, 60.0])
    with path.open(newline="", encoding="utf-8") as coords:
        rows = list(csv.DictReader(coords))
    assert [row["x_mm"] for row in rows] == ["1", "10.0"]
    assert [row["source"] for row in rows] == ["robot", "robot"]
    assert all("level" in row for row in rows)


def test_prints_and_thread_crashes_reach_the_console_log():
    script = f"""
import sys, threading
sys.path.insert(0, {str(REPO)!r})
from core import log
buffer = log.setup()
print("measured 4 markers")
print("half a line", end="")
print(" and the rest")
crash = threading.Thread(target=lambda: 1 / 0, name="vision")
crash.start()
crash.join()
for line in buffer.since(0):
    sys.__stdout__.write(repr((line.level, line.text)) + "\\n")
"""
    result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True,
                            timeout=60)
    records = [ast.literal_eval(line) for line in result.stdout.splitlines()]
    assert (20, "measured 4 markers") in records
    assert (20, "half a line and the rest") in records
    crash = [text for level, text in records if level == 40]
    assert len(crash) == 1
    assert crash[0].startswith("Unexpected error in vision") and "ZeroDivisionError" in crash[0]
