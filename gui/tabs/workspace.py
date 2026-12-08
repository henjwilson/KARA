"""Workspace: where the gripper reaches the table, and what stands on it."""

from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QCheckBox, QDoubleSpinBox, QHBoxLayout, QSpinBox

from core.state import StationState
from core.vision import REACH_LEGEND
from gui.tabs import (
    Page,
    SettingCheck,
    add_row,
    add_wide,
    button,
    confirm,
    dot,
    label,
    set_note,
    set_text,
)
from reach_map import MAX_RADIUS_MM, MIN_YAW_DEG, SPACING_MM, X_RANGE_MM, Y_RANGE_MM


def _spin(low: float, high: float, value: float, suffix: str) -> QDoubleSpinBox:
    spin = QDoubleSpinBox()
    spin.setRange(low, high)
    spin.setDecimals(0)
    spin.setValue(value)
    spin.setSuffix(suffix)
    spin.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
    return spin


class WorkspacePage(Page):
    title = "Workspace"

    def __init__(self, station) -> None:
        super().__init__(station)
        grid = self.section("Outlines")
        grid.addWidget(self.bind(SettingCheck(station, "vision.show_reach",
                                              "Green reach outline  (Z)")), 0, 0)
        grid.addWidget(self.bind(SettingCheck(station, "vision.show_border",
                                              "Blue table boundary")), 0, 1)
        add_wide(grid, label(REACH_LEGEND + " The blue boundary runs from the markers out to "
                             "the far edge of the green outline.", "muted"), 1)

        grid = self.section("Reach map")
        self.reach = label()
        add_wide(grid, self.reach, 0)
        add_wide(grid, label(
            f"Worked out in robot XY every {SPACING_MM:.0f} mm over X {X_RANGE_MM[0]:.0f} to "
            f"{X_RANGE_MM[1]:.0f}, Y {Y_RANGE_MM[0]:.0f} to {Y_RANGE_MM[1]:.0f} mm, out to "
            f"{MAX_RADIUS_MM:.0f} mm, needing {MIN_YAW_DEG} deg of vertical yaw. It belongs to "
            "the arm and the table height, so rebuild it only if the table height changes.",
            "muted"), 1)
        row = QHBoxLayout()
        self.build = button("Build reach map", self._build, "Takes several minutes")
        self.cancel = button("Cancel build", station.cancel_job)
        row.addWidget(self.build)
        row.addWidget(self.cancel)
        row.addWidget(button("Reload", station.reload))
        row.addStretch()
        add_wide(grid, row, 2)

        grid = self.section("Advanced Workspace · check a spot", advanced=True)
        self.x = _spin(-600, 600, 250, " mm")
        self.y = _spin(-600, 600, 0, " mm")
        self.level = QSpinBox()
        self.level.setRange(0, 3)
        self.level.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.yaw = _spin(0, 89, 0, " deg")
        self.use_yaw = QCheckBox("and a block turned")
        self.use_yaw.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        add_row(grid, "X", self.x)
        add_row(grid, "Y", self.y)
        add_row(grid, "Level", self.level, tip="Cubes under the spot")
        add_row(grid, "", self.use_yaw, self.yaw)
        self.check = button("Check reach and grip", self._check,
                            "Works out the gripper headings that reach the spot; nothing moves")
        add_wide(grid, self.check, keep_size=True)
        self.result = label(name="value")
        add_wide(grid, self.result)

        grid = self.section("Advanced Workspace · towers", advanced=True)
        self.towers = label(name="value")
        add_wide(grid, self.towers, 0)
        self.finish()

    def _build(self) -> None:
        if confirm(self, "Build the reach map",
                   "Rebuild the reach map? It takes several minutes and holds the robot "
                   "worker (no jogging) until it finishes or is cancelled. The current map is "
                   "kept until the new one is saved."):
            self.station.build_reach_map()

    def _check(self) -> None:
        self.station.check_reach(self.x.value(), self.y.value(), self.level.value(),
                                 self.yaw.value() if self.use_yaw.isChecked() else None)

    def show_state(self, state: StationState) -> None:
        vision = state.vision
        set_text(self.reach, f"{dot(vision.reach_ok)} " + (
            "Reach map loaded." if vision.reach_ok else
            "No reach map drawn: it needs the table calibration and the saved map."))
        building = state.job == "Building reach map"
        self.build.setEnabled(not state.busy and not state.seeking)
        self.cancel.setEnabled(building)
        self.check.setEnabled(not state.busy)
        set_note(self.result, state.reach_result)
        towers = vision.towers
        set_text(self.towers, "\n".join(f"X {x:.0f}  Y {y:.0f}: {cubes} cubes"
                                        for x, y, cubes in towers) or "No towers seen.")
