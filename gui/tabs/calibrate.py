"""Calibrate: map the camera onto the table from the four ArUco markers."""

from __future__ import annotations

from PySide6.QtWidgets import QHBoxLayout, QProgressBar

from core.settings import DICTIONARIES
from core.state import StationState
from core.vision import MARKER_IDS
from gui.tabs import (
    Page,
    SettingChoice,
    SettingFloat,
    add_row,
    add_wide,
    button,
    confirm,
    dot,
    label,
    set_text,
)
from table_map import CALIBRATION_FRAMES, CAMERA_SHIFT_WARN_PX, MARKER_ROBOT_COORDS_MM


class CalibratePage(Page):
    title = "Calibrate"

    def __init__(self, station) -> None:
        super().__init__(station)
        grid = self.section("Marker visibility")
        self.markers = {}
        for marker_id in MARKER_IDS:
            x, y, z = MARKER_ROBOT_COORDS_MM[marker_id]
            seen = label()
            seen.setWordWrap(False)
            self.markers[marker_id] = seen
            add_row(grid, f"ID {marker_id}", seen,
                    label(f"robot X {x:.1f}  Y {y:.1f}  Z {z:.1f} mm", "muted"))
        self.shift = label()
        add_wide(grid, self.shift)

        grid = self.section("Table calibration")
        row = QHBoxLayout()
        self.calibrate = button("Calibrate table  (T T)", self._calibrate)
        self.cancel = button("Cancel", station.cancel_table_calibration)
        row.addWidget(self.calibrate)
        row.addWidget(self.cancel)
        row.addStretch()
        add_wide(grid, row, 0)
        self.progress = QProgressBar()
        self.progress.setRange(0, CALIBRATION_FRAMES)
        self.progress.setFormat(f"%v / {CALIBRATION_FRAMES} frames with all four markers")
        add_wide(grid, self.progress, 1)
        add_row(grid, "Marker dictionary", self.bind(SettingChoice(
            station, "vision.dictionary", [(d, d) for d in DICTIONARIES])))
        add_row(grid, "Marker size", self.bind(SettingFloat(
            station, "vision.marker_size_mm", 0.5, 1, " mm", special="measure")),
            tip="Printed marker side; 'measure' works it out from the touched points")
        add_wide(grid, label("Drop-calibrate pairs are kept with the calibration and carried "
                             "into the new one through the four markers, as long as the "
                             "markers haven't moved on the table.", "muted"))

        grid = self.section("Calibration details", advanced=True)
        self.validity = label()
        self.info = label(name="muted")
        self.pairs = label()
        add_wide(grid, self.validity, 0)
        add_wide(grid, self.info, 1)
        add_wide(grid, self.pairs, 2)
        row = QHBoxLayout()
        row.addWidget(button("Reload", station.reload,
                             "Reload the calibration, reach map and drop pairs from disk"))
        row.addWidget(button("Refine mapping", self._refine,
                             "Correct the map with blocks measured both ways: Y saves what "
                             "the camera sees, then C saves the TCP touched to each block"))
        row.addStretch()
        add_wide(grid, row, 3)
        self.finish()

    def _calibrate(self) -> None:
        if confirm(self, "Calibrate the table",
                   "Recalibrate the table from the four markers? Keep them in view and "
                   "clear of hands and the arm."):
            self.station.calibrate_table()

    def _refine(self) -> None:
        if confirm(self, "Refine the mapping",
                   "Correct the saved map with the camera/robot pairs logged since it last "
                   "changed? The current map is kept in the file's history."):
            self.station.refine_calibration()

    def show_state(self, state: StationState) -> None:
        seen = set(state.vision.markers_seen)
        for marker_id, widget in self.markers.items():
            visible = marker_id in seen
            set_text(widget, f"{dot(visible)} {'visible' if visible else 'not seen'}")
        shift = state.vision.camera_shift_px
        if shift is None:
            set_text(self.shift, "Camera movement: no calibrated marker in view")
        elif shift > CAMERA_SHIFT_WARN_PX:
            set_text(self.shift, f"{dot(False)} A marker has moved {shift:.0f} px since "
                     "calibrating: the camera or a marker was bumped. Recalibrate.")
        else:
            set_text(self.shift, f"{dot(True)} Camera steady: markers within {shift:.1f} px")
        self.calibrate.setEnabled(not state.table_calibrating and not state.busy)
        self.cancel.setEnabled(state.table_calibrating)
        self.progress.setValue(state.table_progress if state.table_calibrating else 0)
        vision = state.vision
        set_text(self.validity, f"{dot(vision.calibration_ok)} {vision.calibration_message}")
        info = state.calibration
        set_text(self.info, info.summary)
        set_text(self.pairs, f"Drop-calibrate pairs: {info.current_pairs} taken with this map, "
                 f"{info.carried_pairs} of {info.stored_pairs} stored ones carried over")
