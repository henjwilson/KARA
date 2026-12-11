"""Seek/Pick: which blocks seek picks, where they go and how it moves."""

from __future__ import annotations

from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout,
                               QHBoxLayout, QVBoxLayout, QWidget)

from core.settings import BLOCK_COLORS, DROP_POSE_XYZ_MM, RED_DROP_POSE
from core.state import StationState
from gui.tabs import (
    Page,
    SettingCheck,
    SettingFloat,
    SettingInt,
    add_row,
    add_wide,
    button,
    label,
    set_note,
    set_text,
)

POSE_AXES = ("X", "Y", "Z", "Rx", "Ry", "Rz")


class DropDestination(QWidget):
    """Where blocks of one color are let go: home, or a WRF pose."""

    def __init__(self, page: Page, color: str) -> None:
        super().__init__()
        self.page, self.station, self.color = page, page.station, color
        column = QVBoxLayout(self)
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(8)
        row = QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        self.where = QComboBox()
        self.where.addItems(["Home", "Pose"])
        self.where.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.where.currentIndexChanged.connect(self._apply)
        row.addWidget(self.where)
        self.use_current = button("Use current pose", self._use_current,
                                  "Take the arm's present TCP pose")
        row.addWidget(self.use_current)
        row.addStretch()
        column.addLayout(row)
        axes = QGridLayout()
        axes.setContentsMargins(0, 0, 0, 0)
        axes.setHorizontalSpacing(12)
        axes.setVerticalSpacing(8)
        self.values = []
        limits = [*DROP_POSE_XYZ_MM, (-180.0, 180.0), (-180.0, 180.0), (-180.0, 180.0)]
        for index, (axis, (low, high)) in enumerate(zip(POSE_AXES, limits, strict=True)):
            spin = QDoubleSpinBox()
            spin.setRange(low, high)
            spin.setDecimals(1)
            spin.setPrefix(f"{axis} ")
            spin.setKeyboardTracking(False)
            spin.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
            spin.valueChanged.connect(self._apply)
            self.values.append(spin)
            spin.setMinimumWidth(0)
            axes.addWidget(spin, index // 3, index % 3)
            axes.setColumnStretch(index % 3, 1)
        column.addLayout(axes)
        self.sync()

    def sync(self) -> None:
        if any(spin.hasFocus() for spin in self.values):
            return
        pose = self.station.store.get("seek.drops")[self.color]
        with QSignalBlocker(self.where):
            self.where.setCurrentIndex(0 if pose is None else 1)
        for index, spin in enumerate(self.values):
            spin.setEnabled(pose is not None)
            if pose is not None:
                with QSignalBlocker(spin):
                    spin.setValue(pose[index])
        self.use_current.setEnabled(pose is not None)

    def _apply(self) -> None:
        drops = self.station.store.get("seek.drops")
        if self.where.currentIndex() == 0:
            drops[self.color] = None
        else:
            current = drops[self.color]
            values = [spin.value() for spin in self.values]
            # Switching to Pose starts from the arm's pose, or the red drop beside the base.
            drops[self.color] = values if current is not None else list(
                self.page.last_pose or RED_DROP_POSE)
        self.page.show_error(self.station.set_setting("seek.drops", drops))
        self.sync()

    def _use_current(self) -> None:
        pose = self.page.last_pose
        if pose is None:
            self.page.show_error("The arm's pose isn't known: connect first.")
            return
        drops = self.station.store.get("seek.drops")
        drops[self.color] = [round(v, 2) for v in pose]
        self.page.show_error(self.station.set_setting("seek.drops", drops))
        self.sync()


class SeekPage(Page):
    title = "Seek/Pick"

    def __init__(self, station) -> None:
        super().__init__(station)
        self.last_pose: list[float] | None = None
        grid = self.section("Seek")
        row = QHBoxLayout()
        self.start = button("Start seek  (X)", station.start_seek,
                            "Homes the arm, then picks each block of the chosen colors")
        self.end = button("End seek gracefully  (X)", station.end_seek,
                          "No new picks; the pick under way finishes")
        row.addWidget(self.start)
        row.addWidget(self.end)
        row.addStretch()
        add_wide(grid, row, 0)
        self.status = label(name="value")
        add_wide(grid, self.status, 1)
        add_wide(grid, self.bind(SettingCheck(
            station, "seek.dry_run", "Dry run: detect and plan, but don't move the robot")), 2)
        add_wide(grid, self.bind(SettingCheck(
            station, "seek.pick_stacked", "Pick the top block of a stack (stack-aware)")), 3)

        grid = self.section("Colors and where they go")
        self.colors: dict[str, QCheckBox] = {}
        self.destinations = []
        for color in BLOCK_COLORS:
            check = QCheckBox(color)
            check.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            check.toggled.connect(self._colors_changed)
            self.colors[color] = check
            destination = self.bind(DropDestination(self, color))
            row = grid.rowCount()
            grid.addWidget(check, row, 0)
            grid.addWidget(destination, row, 1, 1, -1)
        self.error = label(name="warning")
        add_wide(grid, self.error)

        grid = self.section("Motion configuration", advanced=True)
        add_row(grid, "Travel speed", self.bind(SettingFloat(station, "seek.move_speed", 0.05)))
        add_row(grid, "Descent and carrying speed",
                self.bind(SettingFloat(station, "seek.slow_speed", 0.01)),
                tip="Near the table, and while carrying the block")
        add_row(grid, "Safe height", self.bind(SettingFloat(
            station, "seek.safe_height_mm", 5.0, 1, " mm")),
            tip="Where the descent starts, above the table; drop calibration checked its "
                "orientations from 50 mm")
        add_row(grid, "Grip settle", self.bind(SettingFloat(
            station, "seek.grip_settle_s", 0.1, 1, " s")),
            tip="Lets the arm stop swaying before the jaws close")
        add_row(grid, "J1 offset", self.bind(SettingFloat(
            station, "seek.j1_offset_deg", 0.05, 2, " deg")),
            tip="Added to J1 on every pick, swinging it about the base (+ is "
                "counter-clockwise from above). For an arm turned since the drop pairs were "
                "recorded; keep 0 with pairs recorded as the arm is now")

        grid = self.section("Target details", advanced=True)
        add_row(grid, "Confirmation frames", self.bind(SettingInt(station,
                                                                  "vision.confirm_frames")),
                tip="Frames a block must be seen before the robot goes to it")
        add_row(grid, "Angle stability", self.bind(SettingFloat(
            station, "vision.yaw_stable_deg", 0.5, 1, " deg")),
            tip="The block's angle must hold within this before it is picked")
        add_row(grid, "Angle agreement", self.bind(SettingFloat(
            station, "vision.yaw_min_agreement", 0.05)),
            tip="Share of the confirmation frames that must agree on the angle")
        add_row(grid, "Same-block radius", self.bind(SettingFloat(
            station, "seek.visited_radius_mm", 1.0, 0, " mm")),
            tip="A block this close to a visited one is the same block")
        add_row(grid, "Forget visited after", self.bind(SettingInt(
            station, "seek.forget_after_frames", " frames")),
            tip="An empty visited spot is forgotten after this, so a new block there is picked")

        grid = self.section("Drop correction details", advanced=True)
        add_row(grid, "Pairs used", self.bind(SettingInt(station, "vision.drop_pairs",
                                                         special="all")),
                tip="Use only the most recent N drop-calibrate pairs")
        self.correction = label(name="muted")
        add_wide(grid, self.correction)
        grid.addWidget(button("Reload", station.reload, "Reload the calibration and pairs"),
                       grid.rowCount(), 0)
        self.finish()

    def show_error(self, text: str) -> None:
        set_note(self.error, text)

    def _colors_changed(self) -> None:
        chosen = [c for c, check in self.colors.items() if check.isChecked()]
        self.show_error(self.station.set_setting("seek.colors", chosen))

    def refresh(self, state: StationState) -> None:
        if state.robot.pose is not None:
            self.last_pose = state.robot.pose
        chosen = self.station.store.get("seek.colors")
        for color, check in self.colors.items():
            with QSignalBlocker(check):
                check.setChecked(color in chosen)
        super().refresh(state)

    def show_state(self, state: StationState) -> None:
        if state.seeking:
            text = f"SEEKING{' (dry run)' if self.station.settings.seek.dry_run else ''}"
            text += f"   target: {state.seek_target or 'looking'}"
        else:
            text = "Not seeking"
        text += (f"\npicked {state.picked}   failed {state.failed_picks}   visited "
                 f"{state.visited}   can't grip {state.unreachable}")
        set_text(self.status, text)
        self.start.setEnabled(not state.seeking)
        self.end.setEnabled(state.seeking)
        vision = state.vision
        set_text(self.correction, vision.correction_message if vision.calibration_ok
                 else vision.calibration_message)
