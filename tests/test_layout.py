"""The window as a user meets it, with no robot connected: layout, the side
panels, categories, the expanded view, keys, the console, the camera."""

from __future__ import annotations

import logging
import threading
import time

import cv2
import numpy as np
from conftest import wait_for
from PySide6.QtCore import QEvent, QPoint, QRect, Qt
from PySide6.QtGui import QGuiApplication, QKeyEvent
from PySide6.QtWidgets import QApplication, QLineEdit, QPushButton, QWidget

from gui.navigation import CATEGORIES

log = logging.getLogger("kara.test")


def area(widget: QWidget, window: QWidget) -> QRect:
    return QRect(widget.mapTo(window, QPoint(0, 0)), widget.size())


def choose(window, qtbot, category: str) -> None:
    """Click a category in the menu."""
    menu = window.navigation
    rect = menu.visualItemRect(menu._rows[category])
    qtbot.mouseClick(menu.viewport(), Qt.MouseButton.LeftButton, pos=rect.center())


def page_button(window, category: str, text: str) -> QPushButton:
    page = window.pages[CATEGORIES.index(category)]
    return next(b for b in page.findChildren(QPushButton) if b.text().startswith(text))


def test_layout_panels_and_categories(window, station, cameras, qtbot):
    wait_for(lambda: station.state().camera.state == "running", 10, qtbot, "the camera")

    # Camera is chosen at launch; its settings sit under the camera view,
    # between the console and the menu.
    assert window.current_category == "Camera"
    assert window.stack.currentWidget().horizontalScrollBarPolicy() == (
        Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
    assert not window.console.isVisible()
    assert window.body.sizes()[0] == 0
    assert window.console_float.isVisible()
    assert window.navigation.horizontalScrollBarPolicy() == Qt.ScrollBarPolicy.ScrollBarAlwaysOff
    assert {window.navigation.item(i).text() for i in range(window.navigation.count())} >= {
        "WORKSTATION", "CALIBRATION", "CONFIGURATION"}
    qtbot.mouseClick(window.console_float, Qt.MouseButton.LeftButton)
    assert window.console.text.isVisible()
    camera, settings = area(window.camera, window), area(window.stack, window)
    console, menu = area(window.console, window), area(window.navigation, window)
    assert settings.top() > camera.bottom()
    assert (settings.left(), settings.right()) == (camera.left(), camera.right())
    assert console.right() < settings.left() and settings.right() < menu.left()

    # The side panels collapse independently, and the settings stay, taking the room.
    qtbot.mouseClick(window.console_toggle, Qt.MouseButton.LeftButton)
    assert not window.console.isVisible() and window.navigation.isVisible()
    assert window.body.sizes()[0] == 0 and window.console_float.isVisible()
    qtbot.mouseClick(window.menu_toggle, Qt.MouseButton.LeftButton)
    assert not window.navigation.isVisible() and not window.nav_pane.isVisible()
    assert window.body.sizes()[2] == 0 and window.menu_float.isVisible()
    assert window.console_float.parentWidget() is window.workspace
    assert window.menu_float.parentWidget() is window.workspace
    window.resize(1280, 800)
    qtbot.wait(100)
    assert window.console_float.pos().x() == 12
    assert window.menu_float.pos().x() == (
        window.workspace.width() - window.menu_float.width() - 12)
    assert window.body.sizes()[0] == window.body.sizes()[2] == 0
    assert window.workspace.isVisible()
    assert window.stack.isVisible()
    qtbot.mouseClick(window.console_float, Qt.MouseButton.LeftButton)
    assert window.console.text.isVisible() and not window.nav_pane.isVisible()
    qtbot.mouseClick(window.menu_float, Qt.MouseButton.LeftButton)
    assert window.navigation.isVisible()

    # The splitter under the camera gives the settings more height.
    camera_height, settings_height = window.center.sizes()
    window.center.setSizes([camera_height - 150, settings_height + 150])
    wait_for(lambda: window.stack.height() >= settings_height + 140, 2, qtbot, "the splitter")

    # Each category shows its own settings at once, and none touches the camera.
    frame_id = station.camera.latest()[0]
    for name in CATEGORIES:
        choose(window, qtbot, name)
        page = window.pages[CATEGORIES.index(name)]
        assert window.current_category == name and page.isVisible()
        assert not any(other.isVisible() for other in window.pages if other is not page)
    assert len(cameras.cameras) == 1 and not cameras.cameras[0].released.is_set()
    wait_for(lambda: station.camera.latest()[0] > frame_id + 10, 3, qtbot, "new frames")
    assert station.state().camera.state == "running"


def test_saved_calibration_finds_the_blocks(vision_ready):
    vision = vision_ready.state().vision
    assert vision.calibration_ok and vision.correction_ok and vision.reach_ok
    assert vision.markers_seen == (2, 5, 8, 11)
    assert vision.camera_shift_px < 1.0
    found = sorted((b.color, b.x, b.y) for b in vision.blocks)
    # The synthetic blocks, (color, X, Y) in mm; the drop correction moves
    # them a few mm towards where the arm really lands.
    drawn = sorted([("yellow", 200.0, -100.0), ("red", 230.0, 60.0), ("yellow", 180.0, 150.0)])
    for (color, x, y), (want_color, want_x, want_y) in zip(found, drawn, strict=True):
        assert color == want_color
        assert abs(x - want_x) < 15 and abs(y - want_y) < 15


def test_expanded_view_keeps_stop_reachable(window, qtbot):
    console_was_visible = window.console.isVisible()
    qtbot.mouseDClick(window.camera, Qt.MouseButton.LeftButton)
    assert window.expanded
    assert not (window.stack.isVisible() or window.console.isVisible()
                or window.navigation.isVisible())
    assert window.stop.isVisible() and window.stop.isEnabled()
    qtbot.keyClick(window.camera, Qt.Key.Key_Escape)
    assert not window.expanded and window.isVisible()
    assert window.stack.isVisible() and window.nav_pane.isVisible()
    assert window.console.isVisible() == console_was_visible


def test_keys_reach_the_station_unless_typing(window, station, qtbot, logs):
    qtbot.keyPress(window.camera, Qt.Key.Key_D)
    assert station.held.active() == "d"
    qtbot.keyRelease(window.camera, Qt.Key.Key_D)
    assert station.held.active() is None

    # A key's auto-repeat neither starts nor ends a jog.
    repeat = QKeyEvent(QEvent.Type.KeyPress, Qt.Key.Key_A, Qt.KeyboardModifier.NoModifier,
                       "a", True)
    QApplication.sendEvent(window.camera, repeat)
    assert station.held.active() is None
    # Command shortcuts aren't jogs.
    qtbot.keyPress(window.camera, Qt.Key.Key_D, Qt.KeyboardModifier.ControlModifier)
    assert station.held.active() is None
    qtbot.keyRelease(window.camera, Qt.Key.Key_D, Qt.KeyboardModifier.ControlModifier)

    # In a text box letters are typed, not sent to the arm; Space is still STOP
    # and isn't typed; Esc leaves the box, and then keys reach the station again.
    choose(window, qtbot, "Connection")
    host = window.pages[CATEGORIES.index("Connection")].findChild(QLineEdit)
    qtbot.mouseClick(host, Qt.MouseButton.LeftButton)
    assert host.hasFocus()
    original = host.text()
    host.end(False)
    qtbot.keyPress(host, Qt.Key.Key_D)
    assert station.held.active() is None and host.text() == original + "d"
    qtbot.keyRelease(host, Qt.Key.Key_D)
    qtbot.keyClick(host, Qt.Key.Key_Space)
    assert host.text() == original + "d"
    assert "STOP." in logs()
    qtbot.keyClick(host, Qt.Key.Key_Backspace)
    qtbot.keyClick(host, Qt.Key.Key_Escape)
    assert not host.hasFocus() and window.isVisible()
    assert station.store.get("connection.host") == original
    qtbot.keyPress(window.camera, Qt.Key.Key_D)
    assert station.held.active() == "d"
    # Space lets go of held keys wherever it is pressed.
    qtbot.keyClick(window.navigation, Qt.Key.Key_Space)
    assert station.held.active() is None
    qtbot.keyRelease(window.camera, Qt.Key.Key_D)
    qtbot.keyPress(window.camera, Qt.Key.Key_D)
    assert station.held.active() == "d"

    # Another window taking the keyboard lets go of every held key, though
    # the release never arrives here.
    other = QWidget()
    other.show()
    other.activateWindow()
    wait_for(lambda: not window.isActiveWindow(), 3, qtbot, "the other window to activate")
    assert station.held.active() is None
    other.close()


def test_console_follows_pauses_copies_and_clears(window, qtbot):
    console = window.console
    if not console.text.isVisible():
        qtbot.mouseClick(window.console_float if not console.isVisible()
                         else window.console_toggle, Qt.MouseButton.LeftButton)
    assert console.text.isVisible()
    threading.Thread(target=lambda: log.warning("from another thread")).start()
    wait_for(lambda: "from another thread" in console.text.toPlainText(), 2, qtbot,
             "the line from a thread")
    for number in range(200):
        log.info("filler %d", number)
    wait_for(lambda: "filler 199" in console.text.toPlainText(), 2, qtbot)
    bar = console.text.verticalScrollBar()
    assert bar.value() == bar.maximum() > 0

    # Pausing auto-scroll keeps the line being read in place while lines
    # arrive, even once the console is full and drops its oldest lines.
    qtbot.mouseClick(console.follow, Qt.MouseButton.LeftButton, pos=QPoint(6, 6))
    assert not console.follow.isChecked()
    bar.setValue(bar.maximum() // 2)
    reading = console.text.firstVisibleBlock().text()
    for number in range(50):
        log.info("more %d", number)
    wait_for(lambda: "more 49" in console.text.toPlainText(), 2, qtbot)
    assert console.text.firstVisibleBlock().text() == reading
    assert bar.value() < bar.maximum()
    qtbot.mouseClick(console.follow, Qt.MouseButton.LeftButton, pos=QPoint(6, 6))
    assert bar.value() == bar.maximum()

    copy = next(b for b in console.findChildren(QPushButton) if b.text() == "Copy")
    qtbot.mouseClick(copy, Qt.MouseButton.LeftButton)
    copied = QGuiApplication.clipboard().text()
    assert "from another thread" in copied and "more 49" in copied
    clear = next(b for b in console.findChildren(QPushButton) if b.text() == "Clear")
    qtbot.mouseClick(clear, Qt.MouseButton.LeftButton)
    assert console.text.toPlainText() == ""
    log.info("after clearing")
    wait_for(lambda: "after clearing" in console.text.toPlainText(), 2, qtbot)
    assert "more 49" not in console.text.toPlainText()


def test_snapshot_saves_the_frame_and_the_view(window, station, data_paths, table_frame, qtbot):
    wait_for(lambda: station.latest_view()[1] is not None, 10, qtbot, "the first view")
    qtbot.mouseClick(page_button(window, "Camera", "Snapshot"), Qt.MouseButton.LeftButton)
    saved = sorted(data_paths.snapshots.glob("kara-*.png"))
    assert len(saved) == 2
    frame = cv2.imread(str(next(p for p in saved if not p.stem.endswith("-view"))))
    view = cv2.imread(str(next(p for p in saved if p.stem.endswith("-view"))))
    assert np.array_equal(frame, table_frame)
    assert view.shape == table_frame.shape and not np.array_equal(view, table_frame)


def test_stopped_camera_rests_and_starts_again(window, vision_ready, cameras, qtbot):
    station = vision_ready
    qtbot.mouseClick(page_button(window, "Camera", "Stop"), Qt.MouseButton.LeftButton)
    wait_for(lambda: station.state().camera.state == "stopped", 5, qtbot)
    assert cameras.cameras[0].released.is_set()
    wait_for(lambda: station.latest_view()[0] == station.camera.latest()[0], 2, qtbot,
             "the last frame to be processed")
    view_id = station.latest_view()[0]

    # With no frames coming, the station must idle rather than spin.
    started = time.process_time()
    qtbot.wait(1000)
    assert time.process_time() - started < 0.5
    assert station.latest_view()[0] == view_id

    qtbot.mouseClick(page_button(window, "Camera", "Start"), Qt.MouseButton.LeftButton)
    wait_for(lambda: station.latest_view()[0] > view_id + 5, 5, qtbot, "frames again")
    assert len(cameras.cameras) == 2 and station.state().camera.state == "running"


def test_overlays_and_thresholds_change_what_is_drawn_and_found(window, vision_ready, table_frame,
                                                               qtbot):
    station = vision_ready
    choose(window, qtbot, "Detection")
    page = window.pages[CATEGORIES.index("Detection")]
    boxes = [box for box in page.bound if hasattr(box, "isChecked")]
    for box in boxes:
        if box.isChecked():
            qtbot.mouseClick(box, Qt.MouseButton.LeftButton, pos=QPoint(6, box.height() // 2))
    view_id = station.latest_view()[0]
    wait_for(lambda: station.latest_view()[0] > view_id + 2, 3, qtbot)
    assert np.array_equal(station.latest_view()[1], table_frame)
    for box in boxes:
        qtbot.mouseClick(box, Qt.MouseButton.LeftButton, pos=QPoint(6, box.height() // 2))
    view_id = station.latest_view()[0]
    wait_for(lambda: station.latest_view()[0] > view_id + 2, 3, qtbot)
    assert not np.array_equal(station.latest_view()[1], table_frame)

    # Blocks smaller than the minimum area are not blocks.
    minimum_area = next(box for box in page.bound if getattr(box, "key", "") ==
                        "vision.min_area_px")
    minimum_area.setValue(19000)
    wait_for(lambda: not station.state().vision.blocks, 5, qtbot, "the blocks to go")
    minimum_area.setValue(400)
    wait_for(lambda: len(station.state().vision.blocks) == 3, 5, qtbot, "the blocks back")
