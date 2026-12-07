"""Camera: which camera, its size, exposure and focus."""

from __future__ import annotations

from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import QCheckBox, QComboBox, QHBoxLayout, QSlider, QWidget

from core.state import StationState
from gui.tabs import Page, SettingInt, add_row, add_wide, button, label, set_note, set_text

RESOLUTIONS = ((640, 480), (1280, 720), (1920, 1080))


class CameraPage(Page):
    title = "Camera"

    def __init__(self, station, expand) -> None:
        super().__init__(station)
        grid = self.section("Camera")
        self.status = label(name="value")
        add_wide(grid, self.status, 0)
        self.device = self.bind(SettingInt(station, "camera.device"))
        self.device.valueChanged.connect(lambda _: station.restart_camera())
        add_row(grid, "Device", self.device, tip="Camera index; 0 is usually the first camera")
        self.resolution = QComboBox()
        self.resolution.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.resolution.addItems([f"{w} x {h}" for w, h in RESOLUTIONS])
        self.resolution.currentIndexChanged.connect(self._resolution)
        add_row(grid, "Resolution", self.resolution,
                tip="The table calibration is only valid at the size it was made at")
        buttons = QHBoxLayout()
        self.start = button("Start", station.start_camera)
        self.stop = button("Stop", station.stop_camera)
        buttons.addWidget(self.start)
        buttons.addWidget(self.stop)
        buttons.addWidget(button("Snapshot", station.snapshot,
                                 "Save the frame and the annotated view as PNGs"))
        self.expand = button("Expand view", expand, "Camera only; again to restore "
                             "(double-click the view too)")
        buttons.addWidget(self.expand)
        buttons.addStretch()
        add_wide(grid, buttons)

        grid = self.section("Exposure and focus")
        self.controls_note = label(name="warning")
        add_wide(grid, self.controls_note, 0)
        self.auto_exposure = QCheckBox("Auto exposure  (1)")
        self.auto_exposure.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.auto_exposure.toggled.connect(station.camera.set_auto_exposure)
        self.exposure = self._slider(station.camera.set_exposure)
        self.exposure_value = label(name="value")
        add_wide(grid, self.auto_exposure)
        add_row(grid, "Exposure", self.exposure, self.exposure_value,
                tip="Moving it turns auto exposure off")
        self.auto_focus = QCheckBox("Autofocus  (2)")
        self.auto_focus.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.auto_focus.toggled.connect(station.camera.set_auto_focus)
        self.focus = self._slider(station.camera.set_focus)
        self.focus_value = label(name="value")
        add_wide(grid, self.auto_focus)
        add_row(grid, "Focus", self.focus, self.focus_value, tip="Moving it turns autofocus off")
        add_wide(grid, label("Exposure and focus are set on the camera over USB and stay "
                             "there after KARA closes.", "muted"))
        self._sync_resolution()
        self.finish()

    def _slider(self, apply) -> QSlider:
        slider = QSlider(Qt.Orientation.Horizontal)
        # Its column only gives it its size hint, too short to set a value finely.
        slider.setMinimumWidth(260)
        slider.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        slider.setTracking(False)
        slider.valueChanged.connect(apply)
        return slider

    def _resolution(self, index: int) -> None:
        width, height = RESOLUTIONS[index]
        if (self.station.settings.camera.width, self.station.settings.camera.height) == (
                width, height):
            return
        if self.station.set_setting("camera.width", width) or self.station.set_setting(
                "camera.height", height):
            self._sync_resolution()
            return
        self.station.restart_camera()

    def _sync_resolution(self) -> None:
        size = (self.station.settings.camera.width, self.station.settings.camera.height)
        with QSignalBlocker(self.resolution):
            if size not in RESOLUTIONS:
                self.resolution.addItem(f"{size[0]} x {size[1]}")
                return
            self.resolution.setCurrentIndex(RESOLUTIONS.index(size))

    def show_state(self, state: StationState) -> None:
        camera = state.camera
        size = f"{camera.frame_size[0]}x{camera.frame_size[1]}" if camera.frame_size else "-"
        text = f"{camera.state.upper()}  device {camera.device}  {size}  {camera.fps:.0f} fps"
        if camera.message:
            text += f"\n{camera.message}"
        set_text(self.status, text)
        running = camera.state in ("running", "opening", "lost")
        self.start.setEnabled(not running)
        self.stop.setEnabled(running)
        controls = camera.controls
        set_note(self.controls_note, "" if controls else
                 (camera.controls_message or "Exposure and focus controls appear once the "
                  "camera runs."))
        for widget in (self.auto_exposure, self.exposure, self.auto_focus, self.focus):
            widget.setEnabled(controls)
        if not controls:
            return
        self._show(self.auto_exposure, self.exposure, self.exposure_value, camera.auto_exposure,
                   camera.exposure, camera.exposure_range)
        self._show(self.auto_focus, self.focus, self.focus_value, camera.auto_focus,
                   camera.focus, camera.focus_range)

    @staticmethod
    def _show(auto: QCheckBox, slider: QSlider, value: QWidget, is_auto: bool, current: int,
              limits: tuple[int, int]) -> None:
        with QSignalBlocker(auto):
            auto.setChecked(is_auto)
        if not slider.isSliderDown():
            with QSignalBlocker(slider):
                slider.setRange(*limits)
                slider.setValue(current)
        set_text(value, "auto" if is_auto else str(current))
