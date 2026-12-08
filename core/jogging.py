"""Cartesian jogging from held keys, one key at a time.

Each held key streams short ``jog_l`` commands, so the arm stops on its own
soon after the key is let go. With Rx free, WRF translation streams
``servo_l`` targets instead and tilts Rx to whatever keeps the target
reachable. Everything here runs on the robot worker's thread: the IK solver
is shared and not thread-safe.
"""

from __future__ import annotations

import logging
import math
import threading
import time

import numpy as np

import core  # noqa: F401  (puts OpenCV/ on the import path)
import parol6.PAROL6_ROBOT as PAROL6_ROBOT
from parol6 import RobotClient
from parol6.config import LIMITS
from parol6.utils.ik import solve_ik
from pinokin import se3_from_rpy

from core.settings import JogSettings

log = logging.getLogger(__name__)

LOOP_HZ = 20
JOG_DURATION = (1.0 / LOOP_HZ) + 0.05
# Speed and acceleration of the servo_l that resyncs the Cartesian streamer.
STREAM_RESET_SPEED = 0.15
STREAM_RESET_ACCEL = 0.30
SPEED_STEP = 0.05
RX_SEARCH_STEP_DEG = 0.5
RX_SEARCH_MAX_DEG = 10.0
# Near wrist singularities IK can "succeed" on a different branch, flipping a
# joint by 90-180 deg; such solutions are treated as unreachable.
MAX_JOINT_STEP_RAD = math.radians(10.0)
# Caps how far the streamed target may run ahead of the arm, so it stops
# promptly on release even if joint velocity limits slowed it down.
MAX_LEAD_MM = 10.0
LINEAR_MAX_MM_S = LIMITS.cart.jog.velocity.linear * 1000.0
ANGULAR_MAX_DEG_S = math.degrees(LIMITS.cart.jog.velocity.angular)
TRANSLATION_INDEX = {"X": 0, "Y": 1, "Z": 2}
RX_OFFSETS = [0.0] + [
    sign * step * RX_SEARCH_STEP_DEG
    for step in range(1, int(RX_SEARCH_MAX_DEG / RX_SEARCH_STEP_DEG) + 1)
    for sign in (1, -1)
]

# Each entry is (axis, direction, frame).
JOG_KEYS = {
    "d": ("X", 1, "WRF"),
    "a": ("X", -1, "WRF"),
    "w": ("Y", 1, "WRF"),
    "s": ("Y", -1, "WRF"),
    "e": ("Z", 1, "WRF"),
    "q": ("Z", -1, "WRF"),
    "j": ("RX", 1, "TRF"),
    "l": ("RX", -1, "TRF"),
    "i": ("RY", 1, "TRF"),
    "k": ("RY", -1, "TRF"),
    "o": ("RZ", 1, "TRF"),
    "u": ("RZ", -1, "TRF"),
    "joint_1_minus": ("J1", -1, "JOINT"),
    "joint_1_plus": ("J1", 1, "JOINT"),
    "joint_2_minus": ("J2", -1, "JOINT"),
    "joint_2_plus": ("J2", 1, "JOINT"),
    "joint_3_minus": ("J3", -1, "JOINT"),
    "joint_3_plus": ("J3", 1, "JOINT"),
    "joint_4_minus": ("J4", -1, "JOINT"),
    "joint_4_plus": ("J4", 1, "JOINT"),
    "joint_5_minus": ("J5", -1, "JOINT"),
    "joint_5_plus": ("J5", 1, "JOINT"),
    "joint_6_minus": ("J6", -1, "JOINT"),
    "joint_6_plus": ("J6", 1, "JOINT"),
}

_target_se3 = np.zeros((4, 4), dtype=np.float64)


class HeldKeys:
    """Keys held down in the station window.

    Fed by the window's own press and release events; losing focus drops
    them all, so a key let go elsewhere can't keep the arm moving.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._held: set[str] = set()

    def press(self, name: str) -> None:
        with self._lock:
            self._held.add(name)

    def release(self, name: str) -> None:
        with self._lock:
            self._held.discard(name)

    def active(self, keys=JOG_KEYS) -> str | None:
        """The first of ``keys`` held, in their order."""
        with self._lock:
            return next((key for key in keys if key in self._held), None)

    def drop(self) -> None:
        """Forget held keys, so a jog needs a fresh press."""
        with self._lock:
            self._held.clear()


def solve_free_rx(pose: list[float], seed_q: np.ndarray) -> tuple[float, np.ndarray] | None:
    """Find the reachable Rx nearest ``pose[3]`` with X, Y, Z, Ry and Rz fixed.

    Uses the server's robot model and IK safety margins, so a pose accepted
    here is one the server's servo_l can track. Only solutions on the same IK
    branch as ``seed_q`` count as reachable.
    """
    x, y, z = (value / 1000.0 for value in pose[:3])
    ry, rz = math.radians(pose[4]), math.radians(pose[5])
    for offset in RX_OFFSETS:
        rx = pose[3] + offset
        se3_from_rpy(x, y, z, math.radians(rx), ry, rz, _target_se3)
        result = solve_ik(PAROL6_ROBOT.robot, _target_se3, seed_q, quiet_logging=True)
        if result.success and np.abs(result.q - seed_q).max() <= MAX_JOINT_STEP_RAD:
            return rx, result.q.copy()
    return None


def clear_cartesian_stream(rbt: RobotClient) -> None:
    """Retire stale Cartesian streaming state before a jog_l starts.

    A new jog_l reuses the server's Cartesian streamer when a STOP or an
    unfinished servo_l left it active, and then fails IK from a stale pose.
    A servo_l to the current pose always resyncs the streamer and finishes
    within a few control ticks.
    """
    pose = rbt.pose(frame="WRF")
    if pose is None:
        return
    rbt.servo_l(pose, speed=STREAM_RESET_SPEED, accel=STREAM_RESET_ACCEL)
    # servo_l is fire-and-forget: give the controller a few ticks to pick it
    # up before polling, or an idle reading could arrive first.
    time.sleep(0.03)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        activity = rbt.activity()
        if activity is None or not activity.command:
            return
        time.sleep(0.01)


class Jogger:
    """Streams the held key's jog, with speed, frame and Rx free from ``config``."""

    def __init__(self, rbt: RobotClient, config: JogSettings) -> None:
        self.rbt = rbt
        self.config = config
        self.moving = False
        self.restart()

    def restart(self) -> None:
        self.last_key: str | None = None
        self.rejected = False

    def halt(self) -> None:
        if self.moving:
            self.rbt.stop()
            self.moving = False
        self.restart()

    def update(self, key: str | None) -> None:
        if key is None:
            # Let the jog duration expire instead of sending STOP: a STOP
            # mid-jog leaves the server's Cartesian streamer latched on a
            # stale pose, and every later jog then fails IK.
            self.moving = False
            self.restart()
            return
        axis, direction, frame = JOG_KEYS[key]
        if axis in TRANSLATION_INDEX:
            frame = self.config.frame
        if key != self.last_key:
            self._begin(key, axis, direction, frame)
        if self.rejected:
            return
        if self.servo_mode:
            self._servo_step(axis, direction)
        else:
            self._jog_step(axis, direction, frame)

    def _begin(self, key: str, axis: str, direction: int, frame: str) -> None:
        self.last_key = key
        self.reach_reported = False
        self.servo_mode = self.config.rx_free and axis in TRANSLATION_INDEX and frame == "WRF"
        angles = self.rbt.angles()
        self.rejected = angles is not None and not any(angles)
        if self.rejected:
            log.warning("Robot is not homed (all joint angles read 0). Home it first (H).")
        elif self.servo_mode:
            pose = self.rbt.pose(frame="WRF")
            if pose is None or angles is None:
                self.rejected = True
                log.warning("Pose unavailable; cannot start the jog.")
            else:
                self.servo_target = list(pose)
                self.servo_seed = np.radians(angles)
        elif not axis.startswith("J"):
            clear_cartesian_stream(self.rbt)

    def _jog_step(self, axis: str, direction: int, frame: str) -> None:
        if axis.startswith("J"):
            index = self.rbt.jog_j(int(axis[1:]) - 1, self.config.speed * direction,
                                   duration=JOG_DURATION, accel=self.config.accel)
        else:
            index = self.rbt.jog_l(frame, axis, self.config.speed * direction,
                                   duration=JOG_DURATION, accel=self.config.accel)
        if index < 0:
            self.rbt.stop()
            self.moving = False
            self.rejected = True
            log.warning("Controller rejected %s jog (result %s). Check the server log "
                        "for its error.", axis, index)
        else:
            self.moving = True

    def _servo_step(self, axis: str, direction: int) -> None:
        index = TRANSLATION_INDEX[axis]
        candidate = list(self.servo_target)
        actual = self.rbt.pose(frame="WRF")
        lead = 0.0 if actual is None else (candidate[index] - actual[index]) * direction
        if lead < MAX_LEAD_MM:
            candidate[index] += direction * self.config.speed * LINEAR_MAX_MM_S / LOOP_HZ
        solved = solve_free_rx(candidate, self.servo_seed)
        if solved is None:
            if not self.reach_reported:
                log.warning("%s reach limit: no reachable Rx within ±%.0f°.",
                            axis, RX_SEARCH_MAX_DEG)
                self.reach_reported = True
            return
        candidate[3], self.servo_seed = solved
        self.servo_target = candidate
        self.rbt.servo_l(candidate, speed=min(1.0, self.config.speed * 1.25),
                         accel=self.config.accel)
        self.moving = True
