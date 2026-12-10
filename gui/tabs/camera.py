"""Camera: which camera, its size, exposure and focus."""

from __future__ import annotations

from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import QCheckBox, QComboBox, QHBoxLayout, QSlider, QSizePolicy, QWidget

from core.state import StationState
from gui.tabs import Page, SettingInt, add_row, add_wide, button, label, set_note, set_text

RESOLUTIONS = ((640, 480), (1280, 720), (1920, 1080))


class CameraPage(Page):
    title = "Camera"

    def __init__(self, station, expand, camera_view) -> None:
        super().__init__(station)
        grid = self.section("Camera")
        self.status = label(name="value")
        add_wide(grid, self.status, 0)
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

        overlay_row = QHBoxLayout()
        self.reference_overlay = QCheckBox("Overlay saved table snapshot")
        self.reference_overlay.setToolTip(
            "Blend the Dec 8 full-table snapshot over the live view; assumes the camera "
            "has not moved")
        self.reference_opacity = QSlider(Qt.Orientation.Horizontal)
        self.reference_opacity.setRange(0, 100)
        self.reference_opacity.setValue(45)
        self.reference_opacity.setMaximumWidth(220)
        self.reference_opacity.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.reference_overlay.toggled.connect(
            lambda enabled: camera_view.set_reference_overlay(
                enabled, self.reference_opacity.value() / 100))
        self.reference_opacity.valueChanged.connect(
            lambda value: camera_view.set_reference_overlay(
                self.reference_overlay.isChecked(), value / 100))
        overlay_row.addWidget(self.reference_overlay)
        overlay_row.addWidget(label("Opacity"), 0)
        overlay_row.addWidget(self.reference_opacity, 1)
        add_wide(grid, overlay_row)

        grid = self.section("Exposure and focus")
        # This section's default spare column is column 5; keep it with the
        # value labels and give the slider columns the expanding space instead.
        grid.setColumnStretch(5, 0)
        grid.setColumnStretch(0, 1)
        self.controls_note = label(name="warning")
        add_wide(grid, self.controls_note, 0)
        self.auto_exposure = QCheckBox("Auto exposure  (1)")
        self.auto_exposure.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.auto_exposure.toggled.connect(station.camera.set_auto_exposure)
        self.exposure = self._slider(station.camera.set_exposure)
        self.exposure_value = label(name="value")
        self.auto_focus = QCheckBox("Autofocus  (2)")
        self.auto_focus.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.auto_focus.toggled.connect(station.camera.set_auto_focus)
        self.focus = self._slider(station.camera.set_focus)
        self.focus_value = label(name="value")
        grid.addWidget(self.auto_exposure, 1, 0, 1, 6)
        grid.addWidget(self.exposure, 2, 0, 1, 5)
        grid.addWidget(self.exposure_value, 2, 5)
        grid.addWidget(self.auto_focus, 3, 0, 1, 6)
        grid.addWidget(self.focus, 4, 0, 1, 5)
        grid.addWidget(self.focus_value, 4, 5)
        add_wide(grid, label("Exposure and focus are set on the camera over USB and stay "
                             "there after KARA closes.", "muted"))
        grid = self.section("Camera Configuration", advanced=True)
        self.device = self.bind(SettingInt(station, "camera.device"))
        self.device.valueChanged.connect(lambda _: station.restart_camera())
        add_row(grid, "Device", self.device, tip="Camera index; 0 is usually the first camera")
        self.resolution = QComboBox()
        self.resolution.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.resolution.addItems([f"{w} x {h}" for w, h in RESOLUTIONS])
        self.resolution.currentIndexChanged.connect(self._resolution)
        add_row(grid, "Resolution", self.resolution,
                tip="The table calibration is only valid at the size it was made at")
        self._sync_resolution()
        self.finish()

    def _slider(self, apply) -> QSlider:
        slider = QSlider(Qt.Orientation.Horizontal)
        slider.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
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
