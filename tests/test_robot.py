"""The arm, driven through the window, on the parol6 simulator: the motion
interlock, homing and jogging, STOP against a graceful end, and drop
calibration up to the hand-lowering step. No hardware is touched (see
conftest)."""

from __future__ import annotations

import math
import time

import pytest
from conftest import wait_for
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QWidget

from core.drop_calibration import Phase
from core.settings import SettingError
from gui.navigation import CATEGORIES

pytestmark = pytest.mark.simulator


def settled_pose(station, qtbot, timeout: float = 10.0) -> list[float]:
    """The pose once two status readings, half a second apart, agree."""
    deadline = time.monotonic() + timeout
    previous = None
    while time.monotonic() < deadline:
        pose = station.state().robot.pose
        if previous is not None and pose is not None and math.dist(pose[:3], previous[:3]) < 0.2:
            return pose
        previous = pose
        qtbot.wait(500)
    raise AssertionError("the arm did not settle")


def press(window, qtbot, key: Qt.Key) -> None:
    qtbot.keyClick(window.camera, key)


def allow_motion(window, qtbot) -> None:
    qtbot.mouseClick(window.motion, Qt.MouseButton.LeftButton)
    wait_for(lambda: window.motion.text() == "Motion allowed", 2, qtbot)


def home(window, station, qtbot, logs) -> list[float]:
    homed = sum("Home complete." in line for line in logs())
    press(window, qtbot, Qt.Key.Key_H)
    wait_for(lambda: sum("Home complete." in line for line in logs()) > homed, 60, qtbot,
             "homing")
    wait_for(lambda: not station.state().busy, 5, qtbot)
    return settled_pose(station, qtbot)


def test_interlock_homing_and_jogging(window, sim_station, qtbot, logs):
    station = sim_station
    wait_for(lambda: window.motion.isEnabled(), 2, qtbot)
    assert window.motion.text() == "Motion locked"
    assert not station.state().robot.estop_pressed
    start = settled_pose(station, qtbot)
    press(window, qtbot, Qt.Key.Key_H)
    assert not station.state().busy
    assert any("motion is locked" in line for line in logs())
    qtbot.keyPress(window.camera, Qt.Key.Key_E)
    qtbot.wait(600)
    qtbot.keyRelease(window.camera, Qt.Key.Key_E)
    assert math.dist(settled_pose(station, qtbot)[:3], start[:3]) < 0.5

    allow_motion(window, qtbot)
    start = home(window, station, qtbot, logs)

    # Holding E raises the TCP straight up; letting go stops it.
    qtbot.keyPress(window.camera, Qt.Key.Key_E)
    qtbot.wait(800)
    qtbot.keyRelease(window.camera, Qt.Key.Key_E)
    raised = settled_pose(station, qtbot)
    assert raised[2] > start[2] + 3
    assert math.dist(raised[:2], start[:2]) < 1

    # A held key whose release never arrives (another window took the
    # keyboard) still stops the jog.
    qtbot.keyPress(window.camera, Qt.Key.Key_E)
    qtbot.wait(400)
    other = QWidget()
    other.show()
    other.activateWindow()
    wait_for(lambda: not window.isActiveWindow(), 3, qtbot, "the other window")
    stopped = settled_pose(station, qtbot)
    qtbot.wait(600)
    assert abs(station.state().robot.pose[2] - stopped[2]) < 0.3
    assert stopped[2] < raised[2] + 30
    other.close()
    window.activateWindow()
    qtbot.keyRelease(window.camera, Qt.Key.Key_E)

    # Locked again, keys don't move it.
    qtbot.mouseClick(window.motion, Qt.MouseButton.LeftButton)
    wait_for(lambda: window.motion.text() == "Motion locked", 2, qtbot)
    qtbot.keyPress(window.camera, Qt.Key.Key_E)
    qtbot.wait(600)
    qtbot.keyRelease(window.camera, Qt.Key.Key_E)
    assert math.dist(settled_pose(station, qtbot)[:3], stopped[:3]) < 0.5


def test_stop_halts_a_pick_midway_and_end_lets_it_finish(window, sim_station, vision_ready, qtbot,
                                                          logs):
    station = sim_station
    allow_motion(window, qtbot)
    home_pose = home(window, station, qtbot, logs)

    def picking_and_moving() -> bool:
        state = station.state()
        before = state.robot.pose
        qtbot.wait(260)
        after = station.state().robot.pose
        return (state.job.startswith("Seek: picking") and before is not None
                and after is not None and math.dist(before[:3], after[:3]) > 0.5)

    # STOP aborts at once: the arm holds where it is, seek ends, nothing else runs.
    press(window, qtbot, Qt.Key.Key_X)
    wait_for(picking_and_moving, 60, qtbot, "a pick move")
    press(window, qtbot, Qt.Key.Key_Space)
    stopped_at = time.monotonic()
    wait_for(lambda: not station.state().busy, 10, qtbot, "the job to end")
    assert time.monotonic() - stopped_at < 1.5
    assert not station.state().seeking
    held = settled_pose(station, qtbot)
    assert math.dist(held[:3], home_pose[:3]) > 5
    qtbot.wait(800)
    assert math.dist(station.state().robot.pose[:3], held[:3]) < 0.5
    assert station.state().picked == 0
    assert any("Stopped. The arm is holding where it is." in line for line in logs())

    # Ending gracefully lets the pick under way finish, then starts no other.
    press(window, qtbot, Qt.Key.Key_X)
    wait_for(lambda: station.state().job.startswith("Seek: picking"), 60, qtbot, "a pick")
    assert window.end.isEnabled() and window.end.text() == "End seek"
    qtbot.mouseClick(window.end, Qt.MouseButton.LeftButton)
    assert not station.state().seeking
    wait_for(lambda: station.state().picked == 1, 90, qtbot, "the pick to finish")
    wait_for(lambda: not station.state().busy, 30, qtbot)
    qtbot.wait(1500)
    assert station.state().picked == 1 and not station.state().busy


def test_each_drop_off_starts_a_fresh_left_to_right_scan(window, sim_station, vision_ready,
                                                        qtbot, logs):
    station = sim_station
    allow_motion(window, qtbot)
    home(window, station, qtbot, logs)

    def picks() -> list[str]:
        return [line.split("Picking ", 1)[1] for line in logs() if "Picking " in line]

    # The still camera keeps showing the picked block, as if a new one had
    # been put in its place: once it is dropped off, seek goes straight back
    # to the leftmost block instead of counting that spot as done.
    press(window, qtbot, Qt.Key.Key_X)
    wait_for(lambda: station.state().picked == 1, 120, qtbot, "the first pick")
    wait_for(lambda: len(picks()) == 2, 60, qtbot, "the next pick")
    assert picks()[1] == picks()[0]
    assert station.state().visited == 1 and station.state().unreachable == 0
    press(window, qtbot, Qt.Key.Key_Space)
    wait_for(lambda: not station.state().busy, 10, qtbot, "the stop")


def test_drop_calibration_to_the_hand_lowering_then_stop(window, sim_station, vision_ready,
                                                         data_paths, qtbot, logs):
    station = sim_station
    rows = data_paths.coords_csv.read_bytes()
    page = window.pages[CATEGORIES.index("Cal. Drop")]
    page.parameters[0].setValue(3)
    assert station.settings.drop.points == 3
    # The run moves at the speeds set on the page when it was planned.
    page.parameters[4].setValue(0.3)
    page.parameters[5].setValue(0.1)
    assert (station.settings.drop.move_speed, station.settings.drop.slow_speed) == (0.3, 0.1)

    press(window, qtbot, Qt.Key.Key_M)
    assert station.state().drop.phase == Phase.IDLE
    press(window, qtbot, Qt.Key.Key_M)
    wait_for(lambda: station.state().drop.phase == Phase.READY, 120, qtbot, "the plan")
    assert window.current_category == "Cal. Drop"
    assert station.state().drop.total == 3

    # Planning needs no motion, but running does.
    press(window, qtbot, Qt.Key.Key_Return)
    assert station.state().drop.phase == Phase.READY and not station.state().busy
    allow_motion(window, qtbot)
    press(window, qtbot, Qt.Key.Key_Return)
    wait_for(lambda: station.state().drop.phase == Phase.LOWERING, 120, qtbot,
             "the arm to reach the first point")
    wait_for(lambda: station.state().drop.height_mm is not None, 5, qtbot)

    # Q lowers the block by hand.
    start = settled_pose(station, qtbot)
    qtbot.keyPress(window.camera, Qt.Key.Key_Q)
    qtbot.wait(1000)
    qtbot.keyRelease(window.camera, Qt.Key.Key_Q)
    lowered = settled_pose(station, qtbot)
    assert start[2] - lowered[2] > 1.5
    assert math.dist(start[:2], lowered[:2]) < 1

    # STOP ends the run where the arm is, with nothing logged.
    press(window, qtbot, Qt.Key.Key_Space)
    wait_for(lambda: station.state().drop.phase == Phase.CANCELLED, 3, qtbot)
    wait_for(lambda: not station.state().busy, 3, qtbot)
    held = settled_pose(station, qtbot)
    assert math.dist(held[:3], lowered[:3]) < 0.5
    assert data_paths.coords_csv.read_bytes() == rows


def test_the_j1_offset_turns_each_pick_about_the_base(store):
    import numpy as np
    import parol6.PAROL6_ROBOT as model
    from placement import plan_pick, preferred_heading

    from core.seek import turned

    def tcp_xy(angles) -> np.ndarray:
        return np.asarray(model.robot.fkine(np.radians(angles)))[:2, 3] * 1000

    x, y, z = 200.0, 50.0, -12.0
    plan = plan_pick(x, y, z, 50.0, 0.0, prefer=preferred_heading(x, y, z, 50.0))
    assert np.allclose(tcp_xy(plan.angles), (x, y), atol=0.1)
    # The turned XY is exactly where the turned joints put the tool, so the
    # straight descent from above the block doesn't slide sideways.
    for offset in (1.06, -2.5):
        tx, ty, moved = turned(x, y, plan, offset)
        assert moved.angles[0] == pytest.approx(plan.angles[0] + offset)
        assert moved.angles[1:] == plan.angles[1:]
        assert np.allclose(tcp_xy(moved.angles), (tx, ty), atol=0.1)
        assert math.dist((tx, ty), (x, y)) == pytest.approx(
            math.hypot(x, y) * math.radians(abs(offset)), rel=0.01)
    assert turned(x, y, plan, 0.0) == (x, y, plan)

    for bad in (float("nan"), float("inf"), 6.0, -6.0):
        store.set("seek.j1_offset_deg", 0.5)
        with pytest.raises(SettingError):
            store.set("seek.j1_offset_deg", bad)
        assert store.get("seek.j1_offset_deg") == 0.5
