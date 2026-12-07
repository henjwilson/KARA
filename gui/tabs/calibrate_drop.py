"""Cal. Drop: collect camera/robot pairs by placing a block across the table."""

from __future__ import annotations

from PySide6.QtWidgets import QGridLayout, QHBoxLayout, QPlainTextEdit, QProgressBar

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

ABOUT = ("Each run places the block at points it hasn't logged yet (two in three inside the "
         "green reach outline, at three gripper headings each) and logs where the camera sees "
         "it. Run it again to add more; a stopped run carries on where it stopped.")


class CalibrateDropPage(Page):
    title = "Cal. Drop"

    def __init__(self, station) -> None:
        super().__init__(station)
        self.column.addWidget(label(ABOUT, "muted"))
        grid = self.section("Run")
        self.parameters = [
            self.bind(SettingInt(station, "drop.points")),
            self.bind(SettingFloat(station, "drop.safe_height_mm", 5.0, 1, " mm")),
            self.bind(SettingFloat(station, "drop.stop_height_mm", 1.0, 1, " mm")),
            self.bind(SettingInt(station, "drop.level")),
        ]
        add_row(grid, "New points", self.parameters[0])
        add_row(grid, "Safe height", self.parameters[1],
                tip="TCP height above the table when travelling")
        add_row(grid, "Stop height", self.parameters[2],
                tip="TCP height above the table where it waits to be lowered")
        add_row(grid, "Level", self.parameters[3],
                tip="Cubes under the release; put them there by hand at each point")
        row = QHBoxLayout()
        self.plan = button("Plan points  (M M)", station.plan_drop_calibration,
                           "Works out the next points; nothing moves")
        self.run = button("Run  (Enter)", station.run_drop_calibration,
                          "Closes the gripper on the block, homes, and starts the points")
        self.finish_point = button("Finish after this point", station.finish_drop_calibration,
                                   "Ends the run once this point is done and regripped")
        self.cancel = button("Cancel  (Esc)", station.cancel_drop_calibration,
                             "Stops at once and leaves the arm where it is")
        self.reset = button("Reset", station.reset_drop_calibration)
        for widget in (self.plan, self.run, self.finish_point, self.cancel, self.reset):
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

        grid = self.section("Plan")
        self.plan_text = QPlainTextEdit()
        self.plan_text.setReadOnly(True)
        self.plan_text.setMinimumHeight(120)
        add_wide(grid, self.plan_text, 0)
        self.summary = label()
        add_wide(grid, self.summary, 1)
        self.finish()

    def show_state(self, state: StationState) -> None:
        drop = state.drop
        active = drop.phase in (Phase.PLANNING, Phase.READY, *RUNNING_PHASES)
        running = drop.phase in RUNNING_PHASES
        for widget in self.parameters:
            widget.setEnabled(not active)
        self.plan.setEnabled(not active and not state.busy and not state.seeking)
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
