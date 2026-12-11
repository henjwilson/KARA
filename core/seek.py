"""Seek: pick up each block of the chosen colors and drop it where it goes.

Each cycle waits for a block whose position and angle have held steady,
turns its camera position into robot XY with the drop-calibrate correction,
and plans a gripper orientation that lines the jaws up with its sides. The
arm moves the safe height above the block, comes straight down to the TCP
height the drop-calibrate releases had there, grips, lifts and drops the
block at its color's destination. Seek ends by itself once the arm is idle
and nothing is left to pick; ending it lets the current pick finish; Stop
halts the arm at once.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Callable
from dataclasses import replace

import core  # noqa: F401  (puts OpenCV/ on the import path)
from core.robot import ROBOT_ERRORS, RobotWorker
from core.settings import SeekSettings, SettingsStore
from placement import Plan, plan_seek_pick

log = logging.getLogger(__name__)

DRY_RUN_PAUSE_S = 1.0
# Long enough for a block just put down, or one the arm hid, to settle in
# the tracker before seek decides the table is clear.
END_WHEN_EMPTY_S = 3.0


def turned(x: float, y: float, plan: Plan, j1_offset_deg: float) -> tuple[float, float, Plan]:
    """The pick with J1 turned by ``j1_offset_deg``: the joint angles, and the
    TCP XY swung by the same angle about the base axis (positive J1 swings
    the tool counter-clockwise seen from above)."""
    if not j1_offset_deg:
        return x, y, plan
    a = math.radians(j1_offset_deg)
    angles = [plan.angles[0] + j1_offset_deg, *plan.angles[1:]]
    return (x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a),
            replace(plan, angles=angles))


class Visits:
    """Spots seek has picked from, and blocks it couldn't grip.

    A visited spot is forgotten once it has been empty for a while. Seek
    clears all of them after each drop-off, so every pick starts from a fresh
    scan of the table.
    """

    def __init__(self, settings: SeekSettings) -> None:
        self.settings = settings
        self._lock = threading.Lock()
        self._visited: dict[tuple[float, float], int] = {}  # spot -> frames since seen
        self._unreachable: list[tuple[float, float]] = []

    def clear(self) -> None:
        with self._lock:
            self._visited.clear()
            self._unreachable.clear()

    def seen(self, spots: list[tuple[float, float]]) -> None:
        radius = self.settings.visited_radius_mm
        with self._lock:
            for spot in list(self._visited):
                if any(math.dist(spot, s) <= radius for s in spots):
                    self._visited[spot] = 0
                elif self._visited[spot] >= self.settings.forget_after_frames:
                    del self._visited[spot]
                else:
                    self._visited[spot] += 1

    def done(self, x: float, y: float) -> bool:
        radius = self.settings.visited_radius_mm
        with self._lock:
            return any(math.dist((x, y), p) <= radius
                       for p in [*self._visited, *self._unreachable])

    def visit(self, x: float, y: float) -> None:
        with self._lock:
            self._visited[(x, y)] = 0

    def give_up(self, x: float, y: float) -> None:
        with self._lock:
            self._unreachable.append((x, y))

    @property
    def counts(self) -> tuple[int, int]:
        with self._lock:
            return len(self._visited), len(self._unreachable)


class Seek:
    def __init__(self, worker: RobotWorker, store: SettingsStore, visits: Visits) -> None:
        self.worker = worker
        self.store = store
        self.visits = visits
        self.target = ""
        self.picked = 0
        self.failed = 0
        self._empty_since: float | None = None

    @property
    def active(self) -> bool:
        return self.worker.seeking

    def start(self, correction, clear_tracks: Callable[[], None]) -> None:
        """Begin seeking; run on the vision thread right after it reloaded."""
        if self.worker.seeking:
            return
        if correction is None:
            log.warning("Seek needs a table calibration and drop-calibrate pairs; "
                        "see the messages above.")
            return
        settings = self.store.snapshot("seek")
        if not settings.colors:
            log.warning("Seek has no colors to look for; choose some under Seek/Pick.")
            return
        self.visits.clear()
        clear_tracks()
        self.picked = self.failed = 0
        self._empty_since = None
        colors = " and ".join(settings.colors)
        if settings.dry_run:
            self.worker.seeking = True
            log.info("Dry run: looking for %s blocks; plans are logged, nothing moves.", colors)
            return

        def begin() -> None:
            self.worker.home()
            self.worker.gripper(close=False)
            log.info("Looking for %s blocks.", colors)

        if self.worker.submit("Seek: homing", begin):
            self.worker.seeking = True

    def end(self) -> None:
        """Stop looking for blocks, letting the current pick finish."""
        if self.worker.seeking:
            self.worker.seeking = False
            log.info("Seek off; finishing the current pick.")

    def out_of_blocks(self) -> bool:
        """Called while seeking with the arm idle and nothing left to pick:
        True once that has lasted END_WHEN_EMPTY_S, and seek then ends."""
        now = time.monotonic()
        if self._empty_since is None:
            self._empty_since = now
        if now - self._empty_since < END_WHEN_EMPTY_S or not self.worker.seeking:
            return False
        self.worker.seeking = False
        self._empty_since = None
        _, unreachable = self.visits.counts
        skipped = f" ({unreachable} out of reach)" if unreachable else ""
        log.info("No blocks left to pick in view%s: seek ended after %d picked, %d failed.",
                 skipped, self.picked, self.failed)
        return True

    def go_pick(self, target: tuple[float, float, float, float, str], correction) -> None:
        x, y, yaw, height, color = target
        self._empty_since = None
        z = correction.pick_z(x, y, height)
        settings = self.store.snapshot("seek")
        worker = self.worker

        def job() -> None:
            self.target = f"{color} at X={x:.0f} Y={y:.0f}, {yaw:.0f} deg"
            try:
                # Planning is a long IK search, so it stays off the camera thread.
                planned = plan_seek_pick(correction, x, y, z, settings.safe_height_mm, yaw)
                if planned is None:
                    log.warning("Block at X=%.1f Y=%.1f can't be gripped at %.0f deg from "
                                "here; skipping.", x, y, yaw)
                    self.visits.give_up(x, y)
                elif settings.dry_run:
                    px, py, _ = turned(*planned, settings.j1_offset_deg)
                    log.info("Dry run: would pick %s at X=%.1f Y=%.1f Z=%.1f mm  %s",
                             color, px, py, z, planned[2].describe())
                    worker.pause(DRY_RUN_PAUSE_S)
                    self.picked += 1
                else:
                    self.pick_and_drop(planned[0], planned[1], z, planned[2], color, settings)
            finally:
                self.target = ""

        if worker.submit(f"Seek: picking {color}", job, motion=not settings.dry_run):
            self.visits.visit(x, y)

    def pick_and_drop(self, x: float, y: float, z: float, plan: Plan, color: str,
                      settings: SeekSettings) -> None:
        """Pick the block at (x, y) with the TCP at height z, then drop it where
        its color goes. Stop ends it without any recovery move, which would
        otherwise carry on driving the arm."""
        worker = self.worker
        rbt = worker.rbt
        x, y, plan = turned(x, y, plan, settings.j1_offset_deg)
        log.info("Picking %s at X=%.1f Y=%.1f Z=%.1f mm  %s", color, x, y, z, plan.describe())
        above = None
        try:
            worker.run_motion(lambda: rbt.move_j(plan.angles, speed=settings.move_speed,
                                                  wait=False))
            above = rbt.pose(frame="WRF")
            if above is None:
                raise TimeoutError("pose unavailable above the block")
            worker.run_motion(lambda: rbt.move_l([x, y, z, *above[3:]],
                                                 speed=settings.slow_speed, wait=False))
            worker.pause(settings.grip_settle_s)
            worker.gripper(close=True)
            worker.run_motion(lambda: rbt.move_l(above, speed=settings.slow_speed, wait=False))
            drop = settings.drops[color]
            if drop is None:
                worker.home()
            else:
                worker.run_motion(lambda: rbt.move_j(pose=drop, speed=settings.move_speed,
                                                      wait=False))
            worker.gripper(close=False)
            self.picked += 1
            self.visits.clear()
            log.info("Dropped. Scanning the table again, left to right...")
        except ROBOT_ERRORS as exc:
            worker.check_abort()
            self.failed += 1
            log.warning("Pick failed (%s); returning home.", exc)
            if above is not None:
                worker.run_motion(lambda: rbt.move_l(above, speed=settings.slow_speed,
                                                     wait=False))
            worker.home()
            worker.gripper(close=False)
