"""Cal. Drop: collect camera/robot pairs by placing a block across the table."""

from __future__ import annotations

from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QGridLayout, QHBoxLayout, QInputDialog, QMessageBox,
    QPlainTextEdit, QProgressBar,
)

from core.drop_calibration import RUNNING_PHASES, Phase
from core.state import StationState
from gui.tabs import (
    HoldButton,
    Page,
    SettingFloat,
    SettingInt,
    add_row,
    add_wide,
    button,
    label,
    set_note,
    set_text,
)

ABOUT = ("Each run places the block at untested points inside the green reach outline "
         "(three gripper headings per spot) and logs where the camera sees "
         "it. Run it again to add more; a stopped run carries on where it stopped.")


class CalibrateDropPage(Page):
    title = "Cal. Drop"

    def __init__(self, station) -> None:
        super().__init__(station)
        self.column.addWidget(label(ABOUT, "muted"))
        profiles = self.section("Calibration profile")
        self.profile = QComboBox()
        self.profile.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.profile.activated.connect(
            lambda index: station.select_drop_profile(self.profile.itemText(index)))
        add_row(profiles, "Active profile", self.profile,
                tip="The measurements M M plans around and seek's correction is fitted from")
        self.profile_info = label(name="muted")
        add_wide(profiles, self.profile_info)
        row = QHBoxLayout()
        self.create_profile = button("Create", lambda: self._ask_name("create"),
                                     "A new profile with no measurements, made the active one")
        self.save_profile = button("Save", station.save_drop_profile,
                                   "Measurements save to the active profile as they are taken; "
                                   "this writes its files and remembers it for next time")
        self.view_points = QCheckBox("Show saved points on camera")
        self.view_points.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.view_points.toggled.connect(station.vision.set_saved_drop_points_visible)
        self.rename_profile = button("Rename", lambda: self._ask_name("rename"))
        self.delete_profile = button("Delete", self._delete_profile,
                                     "Delete the active profile and its measurements")
        for widget in (self.create_profile, self.save_profile, self.view_points,
                       self.rename_profile,
                       self.delete_profile):
            row.addWidget(widget)
        row.addStretch()
        add_wide(profiles, row)
        grid = self.section("Run")
        self.parameters = [
            self.bind(SettingInt(station, "drop.points")),
            self.bind(SettingFloat(station, "drop.safe_height_mm", 5.0, 1, " mm")),
            self.bind(SettingFloat(station, "drop.stop_height_mm", 1.0, 1, " mm")),
            self.bind(SettingInt(station, "drop.level")),
            self.bind(SettingFloat(station, "drop.move_speed", 0.01)),
            self.bind(SettingFloat(station, "drop.slow_speed", 0.01)),
        ]
        add_row(grid, "New points", self.parameters[0])
        add_row(grid, "Safe height", self.parameters[1],
                tip="TCP height above the table when travelling")
        add_row(grid, "Stop height", self.parameters[2],
                tip="TCP height above the table where it waits to be lowered")
        add_row(grid, "Level", self.parameters[3],
                tip="Cubes under the release; put them there by hand at each point")
        add_row(grid, "Travel speed", self.parameters[4],
                tip="Fraction of full speed between points and going home; set before planning")
        add_row(grid, "Descent and carrying speed", self.parameters[5],
                tip="Fraction of full speed near the table and while holding the block; "
                    "set before planning")
        row = QHBoxLayout()
        self.plan = button("Plan points  (M M)", station.plan_drop_calibration,
                           "Works out the next points; nothing moves")
        self.custom_plan = button(
            "Plan yellow block  (3 angles)", station.plan_custom_drop_calibration,
            "Uses the one stable yellow block in view as the custom point, then plans the "
            "usual three headings. Have the calibration block in the gripper before Run.")
        self.run = button("Run  (Enter)", station.run_drop_calibration,
                          "Closes on the block, then drops, homes, measures, and moves on")
        self.finish_point = button("Finish after this point", station.finish_drop_calibration,
                                   "Ends the run once this point has been measured")
        self.cancel = button("Cancel  (Esc)", station.cancel_drop_calibration,
                             "Stops at once and leaves the arm where it is")
        self.reset = button("Reset", station.reset_drop_calibration)
        for widget in (self.plan, self.custom_plan, self.run, self.finish_point, self.cancel,
                       self.reset):
            row.addWidget(widget)
        row.addStretch()
        add_wide(grid, row)
        self.phase = label(name="mode")
        self.message = label()
        self.progress = QProgressBar()
        add_wide(grid, self.phase)
        add_wide(grid, self.message)
        add_wide(grid, self.progress)

        grid = self.section("Lower the block  (hold keys or buttons)")
        self.reading = label(name="value")
        self.warning = label(name="warning")
        add_wide(grid, self.reading, 0)
        add_wide(grid, self.warning, 1)
        pad = QGridLayout()
        pad.setSpacing(4)
        self.holds = [HoldButton(station, text, key) for text, key in (
            ("Lower  Q", "q"), ("Raise  E", "e"), ("RX  J", "j"), ("RX  L", "l"),
            ("RY  I", "i"), ("RY  K", "k"), ("RZ  U", "u"), ("RZ  O", "o"))]
        for index, hold in enumerate(self.holds):
            pad.addWidget(hold, index % 2, index // 2)
        add_wide(grid, pad, 2, keep_size=True)
        row = QHBoxLayout()
        self.commands = []
        for text, command, tip in (
                ("Slower  [", "slower", ""), ("Faster  ]", "faster", ""),
                ("Release  (Enter)", "enter", "Let go here; in a failed measurement, try again"),
                ("Skip  (S)", "skip", "Skip this point, keeping the block"),
                ("Home  (H)", "home", "Lift straight up, home, and come back here"),
                ("Limit switches  (G)", "limit_home", "Re-reference the joints, then come back"),
                ("Open  (V)", "open", ""), ("Close  (B)", "close", "")):
            widget = button(text, lambda c=command: station.drop_command(c), tip)
            self.commands.append((widget, command))
            row.addWidget(widget)
        row.addStretch()
        add_wide(grid, row, 3)

        grid = self.section("Plan details", advanced=True)
        self.plan_text = QPlainTextEdit()
        self.plan_text.setReadOnly(True)
        self.plan_text.setMinimumHeight(120)
        add_wide(grid, self.plan_text, 0)
        self.summary = label()
        add_wide(grid, self.summary, 1)
        self.finish()

    def _ask_name(self, action: str) -> None:
        if action == "create":
            title, prompt, text = "New calibration profile", "Name:", ""
        else:
            title, prompt = "Rename calibration profile", "New name:"
            text = self.station.drop_profiles.active.name
        name, accepted = QInputDialog.getText(self, title, prompt, text=text)
        if not accepted or not name.strip():
            return
        if action == "create":
            self.station.create_drop_profile(name)
        else:
            self.station.rename_drop_profile(name)

    def _delete_profile(self) -> None:
        name = self.station.drop_profiles.active.name
        answer = QMessageBox.question(
            self, "Delete calibration profile",
            f"Delete '{name}' and all of its drop measurements? This can't be undone.")
        if answer == QMessageBox.StandardButton.Yes:
            self.station.delete_drop_profile()

    def _show_profile(self, state: StationState) -> None:
        profile = state.profile
        names = [self.profile.itemText(i) for i in range(self.profile.count())]
        if names != list(profile.names) or self.profile.currentText() != profile.name:
            with QSignalBlocker(self.profile):
                self.profile.clear()
                self.profile.addItems(profile.names)
                self.profile.setCurrentText(profile.name)
        if profile.error:
            text = profile.error
        else:
            dates = (f"first {profile.first}, last {profile.last}" if profile.drops
                     else "none yet")
            info = state.calibration
            text = (f"{profile.drops} drop(s) logged: {dates}\n"
                    f"Seek's correction uses {info.current_pairs + info.carried_pairs} pair(s): "
                    f"{info.current_pairs} taken with this table map, {info.carried_pairs} "
                    f"carried over\n{profile.location}")
        set_note(self.profile_info, text)
        locked = (state.busy or state.seeking or state.table_calibrating
                  or state.drop.phase in (Phase.PLANNING, *RUNNING_PHASES))
        default = profile.name == profile.names[0]
        for widget in (self.profile, self.create_profile, self.save_profile, self.view_points):
            widget.setEnabled(not locked)
        for widget in (self.rename_profile, self.delete_profile):
            widget.setEnabled(not locked and not default)

    def show_state(self, state: StationState) -> None:
        self._show_profile(state)
        drop = state.drop
        active = drop.phase in (Phase.PLANNING, Phase.READY, *RUNNING_PHASES)
        running = drop.phase in RUNNING_PHASES
        for widget in self.parameters:
            widget.setEnabled(not active)
        self.plan.setEnabled(not active and not state.busy and not state.seeking)
        self.custom_plan.setEnabled(not active and not state.busy and not state.seeking)
        self.run.setEnabled(drop.phase == Phase.READY and not state.busy)
        self.finish_point.setEnabled(running)
        self.cancel.setEnabled(active)
        self.reset.setEnabled(drop.phase in (Phase.READY, Phase.DONE, Phase.CANCELLED,
                                             Phase.FAILED))
        point = f"   point {drop.point}/{drop.total}" if drop.total else ""
        set_text(self.phase, f"{drop.phase.value.upper()}{point}")
        set_note(self.message, drop.message)
        self.progress.setRange(0, max(1, drop.total))
        self.progress.setValue(max(0, drop.point - (1 if running else 0)) if drop.total else 0)
        lowering = drop.phase == Phase.LOWERING
        failed = drop.phase == Phase.MEASURE_FAILED
        for hold in self.holds:
            hold.setEnabled(lowering)
        for widget, command in self.commands:
            widget.setEnabled(lowering or (failed and command in ("enter", "skip")))
        if lowering:
            height = "?" if drop.height_mm is None else f"{drop.height_mm:.1f}"
            reading = (f"TCP {height} mm above where it meets the table   "
                       f"{drop.speed:g} mm/s or deg/s")
        elif drop.phase == Phase.MEASURING:
            reading = f"Measuring: {drop.measured} samples"
        else:
            reading = ""
        set_note(self.reading, reading)
        set_note(self.warning, drop.warning)
        plan = "\n".join(drop.plan)
        if self.plan_text.toPlainText() != plan:
            self.plan_text.setPlainText(plan)
        summary = drop.summary
        if drop.results and not summary:
            position, angle = drop.results[-1]
            summary = f"Last point: off by {position:.1f} mm, angle {angle:+.1f} deg"
        set_note(self.summary, summary)
