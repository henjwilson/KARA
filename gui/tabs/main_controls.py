"""Main: homing, the gripper, Cartesian jogging and saving poses."""

from __future__ import annotations

from PySide6.QtWidgets import QGridLayout, QHBoxLayout

from core.settings import FRAMES
from core.state import StationState
from gui.tabs import (
    HoldButton,
    Page,
    SettingCheck,
    SettingChoice,
    SettingFloat,
    add_row,
    add_wide,
    button,
    label,
    set_note,
    set_text,
)

SHORTCUTS = (
    "Move  A/D X   S/W Y   Q/E Z        Rotate  L/J RX   K/I RY   U/O RZ\n"
    "H home   G calibrated home   V open   B close   Space STOP\n"
    "[ ] speed   - = acceleration   F WRF/TRF   R Rx free\n"
    "P print pose   C save pose   Y save yellow blocks\n"
    "X seek   T T calibrate table   M M drop calibrate (voice on: hold M to talk)\n"
    "1 / 2 auto exposure / focus   "
    "Z reach outline   Esc leave a text box (or quit)"
)


class MainPage(Page):
    title = "Main"

    def __init__(self, station) -> None:
        super().__init__(station)
        grid = self.section("Robot")
        row = QHBoxLayout()
        row.addWidget(button("Home  (H)", station.home))
        row.addWidget(button("Calibrated home  (G)", lambda: station.home(calibrate_joints=True),
                             "Every joint seeks its limit switch again; it ignores anything "
                             "in its way"))
        row.addWidget(button("Open gripper  (V)", lambda: station.gripper(close=False)))
        row.addWidget(button("Close gripper  (B)", lambda: station.gripper(close=True)))
        row.addStretch()
        add_wide(grid, row, 0)

        grid = self.section("Translation jog  (hold a key or a button)")
        pad = QGridLayout()
        pad.setSpacing(4)
        keys = (("X-", "a"), ("X+", "d"), ("Y-", "s"), ("Y+", "w"), ("Z-", "q"), ("Z+", "e"))
        for index, (text, key) in enumerate(keys):
            pad.addWidget(HoldButton(station, f"{text}  {key.upper()}", key),
                          index % 2, index // 2)
        add_wide(grid, pad, 0, keep_size=True)

        grid = self.section("Rotation jog  (tool frame; hold a key or a button)")
        for axis, negative, negative_key, positive, positive_key in (
            ("Rx", "RX-", "l", "RX+", "j"),
            ("Ry", "RY-", "k", "RY+", "i"),
            ("Rz", "RZ-", "u", "RZ+", "o"),
        ):
            add_row(
                grid,
                axis,
                HoldButton(station, f"{negative}  {negative_key.upper()}", negative_key),
                HoldButton(station, f"{positive}  {positive_key.upper()}", positive_key),
            )

        grid = self.section("Joint jog  (hold a button)")
        for joint in range(1, 7):
            add_row(
                grid,
                f"J{joint}",
                HoldButton(station, "−", f"joint_{joint}_minus",
                           "Hold to jog this joint in the negative direction"),
                HoldButton(station, "+", f"joint_{joint}_plus",
                           "Hold to jog this joint in the positive direction"),
            )

        grid = self.section("Jog settings")
        self.speed = self.bind(SettingFloat(station, "jog.speed", 0.05))
        self.accel = self.bind(SettingFloat(station, "jog.accel", 0.05))
        add_row(grid, "Speed  [ ]", self.speed, tip="Share of the arm's jog speed")
        add_row(grid, "Acceleration  - =", self.accel)
        add_row(grid, "Translation frame  F",
                self.bind(SettingChoice(station, "jog.frame", [(f, f) for f in FRAMES])),
                tip="World (WRF) or tool (TRF) axes for X, Y and Z")
        add_wide(grid, self.bind(SettingCheck(
            station, "jog.rx_free", "Rx free  (R): WRF moves tilt Rx to stay reachable")))
        self.jog_note = label(name="warning")
        add_wide(grid, self.jog_note)

        grid = self.section("Pose")
        self.pose = label(name="value")
        self.angles = label(name="value")
        add_row(grid, "TCP (WRF)", self.pose)
        add_row(grid, "Joints", self.angles)
        row = QHBoxLayout()
        row.addWidget(button("Print pose  (P)", station.print_pose))
        row.addWidget(button("Save pose  (C)", station.save_pose,
                             "Append the TCP pose to cartesian_coords.csv"))
        row.addWidget(button("Save yellow blocks  (Y)", station.save_yellow,
                             "Append the table point under each tracked yellow block"))
        row.addStretch()
        add_wide(grid, row)

        grid = self.section("Keyboard shortcuts", advanced=True)
        add_wide(grid, label(SHORTCUTS, "value"), 0)
        self.finish()

    def show_state(self, state: StationState) -> None:
        robot = state.robot
        pose = robot.pose
        set_text(self.pose, "-" if pose is None else
                 "X {:.1f}  Y {:.1f}  Z {:.1f}  Rx {:.1f}  Ry {:.1f}  Rz {:.1f}".format(*pose))
        set_text(self.angles, "-" if robot.angles is None else
                 "  ".join(f"J{i} {a:.1f}" for i, a in enumerate(robot.angles, start=1)))
        if not state.connected:
            note = "Not connected: see Connection."
        elif not state.motion_enabled:
            note = "Motion is locked: enable it in the footer to jog or home."
        elif state.seeking:
            note = "Jogging is off while seeking."
        elif state.busy:
            note = f"Jogging waits for: {state.job}"
        else:
            note = ""
        set_note(self.jog_note, note)
