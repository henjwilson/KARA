"""Drop calibration: camera/robot pairs across the table and gripper angles.

Each run makes the drops it hasn't logged yet, so running it again adds new
ones, and a run that was stopped carries on where it stopped. Every spot is
dropped at 3 gripper headings in a row, since the arm's error changes with
heading. Every point is in the green area of the reach map, dropped at the
heading seek turns the gripper around there and 30 deg either side.

For each point the arm comes down to the stop height above the table; the
user lowers the block by hand until it just touches (Q / E, turning with
J / L, I / K, U / O) and releases it (Enter). The arm lets go, lifts
straight up and homes out of view, the camera measures the block, and the
release pose and the camera position are logged as a pair. Then the arm
goes straight to the next point without picking the block back up.

Everything runs as jobs on the robot worker with the station's own camera.
"""

from __future__ import annotations

import csv
import json
import logging
import math
import queue
import uuid
from collections.abc import Callable
from dataclasses import dataclass, replace
from enum import StrEnum
from pathlib import Path

import cv2
import numpy as np

import core  # noqa: F401  (puts OpenCV/ on the import path)
from core.calibration import append_rows, timestamp
from core.drop_profiles import DropProfiles
from core.jogging import (
    ANGULAR_MAX_DEG_S,
    JOG_DURATION,
    JOG_KEYS,
    LINEAR_MAX_MM_S,
    LOOP_HZ,
    HeldKeys,
    clear_cartesian_stream,
)
from core.robot import HOME_TIMEOUT_S, ROBOT_ERRORS, Aborted, RobotWorker
from core.settings import DataPaths, DropCalSettings
from core.vision import Measurement
from cube_pose import CUBE_SIDE_MM, FOCAL_PX
from pinokin import se3_from_rpy
from placement import (
    HEADING_STEP_DEG,
    HOME_ANGLES,
    GripperError,
    Plan,
    _heading,
    heading_window,
    lifts_straight_up,
    plan_heading,
    preferred_heading,
    set_gripper,
    table_z,
)
from reach_map import test_spots

log = logging.getLogger(__name__)


def _json_safe(value):
    """Convert NumPy calibration values to ordinary JSON types."""
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return value

# Gently accelerated moves: hard starts and stops make the steppers skip,
# which shifts the arm a little more on every trip.
MOVE_ACCEL = 0.3
MOVE_TIMEOUT_S = 60.0
JOG_ACCEL = 0.30
# Speeds in mm/s for Q / E, and deg/s for the rotation keys.
LOWER_SPEEDS = (2.0, 5.0, 10.0, 20.0)
# Headings per spot around the one seek uses in the green area.
GREEN_HEADING_OFFSETS = (-30.0, 0.0, 30.0)
# A logged drop this close in heading (deg) counts as that drop.
SAME_HEADING_DEG = 12.0
# A logged release this close (mm) means a point has been tested.
SAME_POINT_MM = 8.0
# Q stops this far below the table plane, which is only known to a few mm.
FLOOR_BELOW_TABLE_MM = 25.0
# How long the arm keeps moving after a jog ends, which Q has to stop ahead of.
COAST_S = 0.25
LOWER_KEYS = ("q", "e")
ROTATE_KEYS = ("j", "l", "i", "k", "u", "o")
# Camera samples (top face found) whose median is logged.
MEASURE_SAMPLES = 30
MEASURE_TIMEOUT_S = 10.0

COMMANDS = ("enter", "skip", "home", "limit_home", "open", "close", "slower", "faster")


class Phase(StrEnum):
    IDLE = "idle"
    PLANNING = "planning"
    READY = "ready"
    MOVING = "moving"
    LOWERING = "lowering"
    RELEASING = "releasing"
    MEASURING = "measuring"
    MEASURE_FAILED = "measure failed"
    DONE = "done"
    CANCELLED = "cancelled"
    FAILED = "failed"


# Phases in which the arm is under drop calibration's control.
RUNNING_PHASES = (Phase.MOVING, Phase.LOWERING, Phase.RELEASING, Phase.MEASURING,
                  Phase.MEASURE_FAILED)


@dataclass(frozen=True)
class DropCalStatus:
    phase: Phase = Phase.IDLE
    message: str = "Put the yellow block in the gripper, then plan the points."
    point: int = 0
    total: int = 0
    plan: tuple[str, ...] = ()
    height_mm: float | None = None
    speed: float = LOWER_SPEEDS[1]
    warning: str = ""
    measured: int = 0
    results: tuple[tuple[float, float], ...] = ()
    summary: str = ""


def tested_drops(coords_csv: Path, level: int) -> list[tuple[float, float, float]]:
    """Release positions and headings already logged at this level."""
    if not coords_csv.exists():
        return []
    with coords_csv.open(newline="", encoding="utf-8") as coords_file:
        return [(float(r["x_mm"]), float(r["y_mm"]),
                 _heading([float(r[k]) for k in ("rx_deg", "ry_deg", "rz_deg")]))
                for r in csv.DictReader(coords_file)
                if r.get("source") == "robot" and r.get("level") not in (None, "")
                and int(r["level"]) == level]


def spot_plans(
    x: float, y: float, table: float, safe_height: float,
) -> list[tuple[Plan, float, float]]:
    """Plan the three green-area headings at one valid work point."""
    _, width = heading_window(x, y, table, safe_height)
    if width < 90.0:
        return []
    middle, tilt = preferred_heading(x, y, table, safe_height), 0
    low, high = middle - 45.0, middle + 45.0
    headings = [middle + offset for offset in GREEN_HEADING_OFFSETS]
    plans = []
    for heading in headings:
        # The range was found on a coarse grid, so check the heading itself.
        snapped = HEADING_STEP_DEG * round(heading / HEADING_STEP_DEG)
        plan = (plan_heading(x, y, table, safe_height, heading, tilt)
                or plan_heading(x, y, table, safe_height, snapped, tilt))
        if plan is not None:
            plans.append((plan, low, high))
    return plans


def test_points(calibration: dict, reach_map: Path, drops_csv: Path, count: int,
                safe_height: float, level: int, should_stop: Callable[[], bool] = lambda: False,
                ) -> list[tuple[float, float, Plan, float, float, bool]]:
    """The next ``count`` drops with nothing logged at them in ``drops_csv`` yet."""
    z_plane = np.asarray(calibration["table_z_plane"], dtype=float)
    inside = list(test_spots(calibration, reach_map)[0])
    tested = tested_drops(drops_csv, level)
    chosen = []
    occupied = []
    for point in tested:
        spot = point[:2]
        if not any(math.dist(spot, known) <= SAME_POINT_MM for known in occupied):
            occupied.append(spot)
    if not inside:
        return []
    while inside and len(chosen) < count and not should_stop():
        if occupied:
            # Maximin: maximize distance to the nearest distinct location
            # already sampled or selected earlier in this plan.
            spot_index = max(
                range(len(inside)),
                key=lambda i: min(math.dist(inside[i], point) for point in occupied),
            )
        else:
            # test_spots starts near the center, then spreads outward.
            spot_index = 0
        spot = inside.pop(spot_index)
        x, y = spot
        table = table_z(z_plane, x, y) + level * CUBE_SIDE_MM
        untested = []
        for plan, low, high in spot_plans(x, y, table, safe_height):
            heading = plan.ry_range[0]
            tested_here = any(
                math.dist(spot, done[:2]) <= SAME_POINT_MM
                and abs((done[2] - heading + 180.0) % 360.0 - 180.0) <= SAME_HEADING_DEG
                for done in tested
            )
            if not tested_here:
                untested.append((x, y, plan, low, high, False))
        if untested:
            chosen.extend(untested[:count - len(chosen)])
            # Count a location once, regardless of its three headings.
            if not any(math.dist(spot, known) <= SAME_POINT_MM for known in occupied):
                occupied.append(spot)
    return chosen


def released_angle(plan: Plan, release: list[float]) -> float:
    """Block angle commanded at release: the plan's, plus any turning by hand."""
    pose = np.zeros((4, 4))
    se3_from_rpy(0.0, 0.0, 0.0, *np.radians(release[3:]), pose)
    turned = pose[:3, :3] @ plan.rotation.T
    return (plan.ry_range[0] + math.degrees(math.atan2(turned[1, 0], turned[0, 0]))) % 90.0


def summarize(results: list[tuple[float, float]]) -> str:
    if not results:
        return ""
    errors = np.asarray(results)
    angles = errors[:, 1]
    return (f"{len(results)} points measured. Position: {errors[:, 0].mean():.1f} mm on "
            f"average, {errors[:, 0].max():.1f} worst. Angle: {angles.mean():+.1f} deg offset, "
            f"{np.abs(angles - angles.mean()).max():.1f} worst around it.")


class DropCalibration:
    """Plans and runs drop calibration as jobs on the robot worker.

    The user's keys and buttons arrive as commands; held Q / E and rotation
    keys come through ``held``. ``measure`` hands a measurement request to
    the vision thread; ``finished`` runs after a run that logged pairs. A
    plan is made for the active profile and logs to it, even if another
    profile is chosen before it runs.
    """

    def __init__(self, worker: RobotWorker, held: HeldKeys, paths: DataPaths,
                 profiles: DropProfiles, measure: Callable[[Measurement | None], None],
                 finished: Callable[[], None], updated: Callable[[], None] | None = None) -> None:
        self.worker = worker
        self.held = held
        self.paths = paths
        self.profiles = profiles
        self._profile = profiles.active
        self._measure_with = measure
        self._finished = finished
        self._updated = updated or (lambda: None)
        self._commands: queue.SimpleQueue[str] = queue.SimpleQueue()
        self._points: list[tuple[float, float, Plan, float, float, bool]] = []
        self._custom_point: tuple[float, float] | None = None
        self._custom_level: int | None = None
        self._settings = DropCalSettings()
        self._calibration: dict | None = None
        self._finish_after_point = False
        self.status = DropCalStatus()

    @property
    def phase(self) -> Phase:
        return self.status.phase

    @property
    def active(self) -> bool:
        """True from planning until the run ends."""
        return self.phase in (Phase.PLANNING, Phase.READY, *RUNNING_PHASES)

    def _update(self, **changes) -> None:
        self.status = replace(self.status, **changes)

    def command(self, name: str) -> None:
        if name not in COMMANDS:
            raise ValueError(f"unknown drop calibration command {name!r}")
        if self.phase in (Phase.LOWERING, Phase.MEASURE_FAILED):
            self._commands.put(name)

    def _drain(self) -> None:
        while True:
            try:
                self._commands.get_nowait()
            except queue.Empty:
                return

    def _next_command(self, timeout: float) -> str | None:
        try:
            return self._commands.get(timeout=timeout)
        except queue.Empty:
            return None

    # -- Planning ---------------------------------------------------------------------------

    def plan(self, calibration: dict | None, settings: DropCalSettings) -> bool:
        """Plan the next points on the worker; needs no robot. False if it can't start."""
        return self._plan(calibration, settings, None)

    def plan_custom(self, calibration: dict | None, settings: DropCalSettings,
                    x: float, y: float, level: int = 0) -> bool:
        """Plan the usual three angle drops at a detected custom table location."""
        return self._plan(calibration, settings, (x, y), level)

    def _plan(self, calibration: dict | None, settings: DropCalSettings,
              custom_point: tuple[float, float] | None, custom_level: int | None = None) -> bool:
        if self.active:
            log.warning("Drop calibration is already %s.", self.phase.value)
            return False
        if calibration is None:
            log.warning("Drop calibration needs a table calibration first (Calibrate, "
                        "or press T twice).")
            return False
        self._calibration = calibration
        self._settings = settings
        self._profile = self.profiles.active
        self._custom_point = custom_point
        self._custom_level = custom_level
        previous = self.status
        self._update(phase=Phase.PLANNING, message="Planning orientations...", plan=(),
                     point=0, total=0, warning="", results=(), summary="", height_mm=None)
        if not self.worker.submit("Drop calibration: planning", self._plan_job, motion=False):
            self.status = previous
            return False
        return True

    def _plan_job(self) -> None:
        settings = self._settings
        log.info("Planning drop calibration orientations...")
        try:
            if self._custom_point is None:
                points = test_points(self._calibration, self.paths.reach_map, self._profile.csv,
                                     settings.points, settings.safe_height_mm, settings.level,
                                     should_stop=lambda: self.worker.aborting)
            else:
                x, y = self._custom_point
                inside, _ = test_spots(self._calibration, self.paths.reach_map)
                if not inside or min(math.dist((x, y), spot) for spot in inside) > 15.0:
                    self._update(phase=Phase.FAILED,
                                 message="The detected yellow block is outside the green area.")
                    return
                table = table_z(np.asarray(self._calibration["table_z_plane"], dtype=float),
                                x, y) + self._custom_level * CUBE_SIDE_MM
                plans = spot_plans(x, y, table, settings.safe_height_mm)
                if len(plans) != 3:
                    self._update(phase=Phase.FAILED,
                                 message="Could not plan all three headings at this point.")
                    return
                _, width = heading_window(x, y, table, settings.safe_height_mm)
                middle = preferred_heading(x, y, table, settings.safe_height_mm)
                low, high = middle - width / 2, middle + width / 2
                points = [(x, y, plan, low, high, False) for plan, _, _ in plans]
        except FileNotFoundError:
            self._update(phase=Phase.FAILED, message="No reach map: build it under Workspace "
                         "first.")
            log.warning("Drop calibration needs the reach map; build it under Workspace.")
            return
        except Exception as exc:
            self._update(phase=Phase.FAILED, message=f"Planning failed: {exc}")
            raise
        if self.worker.aborting:
            self._update(phase=Phase.CANCELLED, message="Planning stopped.")
            raise Aborted
        if not points:
            self._update(phase=Phase.FAILED, message="No new points to test at this level.")
            log.warning("No new drop calibration points to test.")
            return
        if len(points) < settings.points:
            log.info("Only %d of %d new points are left.", len(points), settings.points)
        lines = []
        for number, (x, y, plan, low, high, outside) in enumerate(points, start=1):
            where = "outside" if outside else "green"
            lines.append(f"{number:2d}: {where:7} X={x:6.1f} Y={y:7.1f} heading range "
                         f"{low:5.0f} to {high:5.0f}  {plan.describe()}")
        log.info("%d points for profile '%s'. Rows go to %s.\n%s", len(points),
                 self._profile.name, self._profile.csv,
                 "\n".join(lines))
        self._points = points
        self._update(phase=Phase.READY, total=len(points), plan=tuple(lines),
                     message=("Custom point from the yellow block; put the calibration block "
                              "in the gripper, then Run (Enter)." if self._custom_point is not None
                              else "Put the yellow block in the gripper, then Run (Enter). "
                                   "It stays at each drop as the arm moves on."))

    # -- Running ------------------------------------------------------------------------------

    def run(self) -> bool:
        """Run the planned points; False if it can't start now."""
        if self.phase != Phase.READY:
            log.warning("Plan the drop calibration points first.")
            return False
        self._finish_after_point = False
        return self.worker.submit("Drop calibration", self._run_job)

    def finish_after_point(self) -> None:
        """End the run once the current point has been measured."""
        if self.phase in RUNNING_PHASES:
            self._finish_after_point = True
            log.info("Drop calibration will end after this point.")

    def reset(self) -> None:
        """Leave a plan or a finished run, back to idle."""
        if self.phase == Phase.READY or self.phase in (Phase.DONE, Phase.CANCELLED,
                                                        Phase.FAILED):
            self._points = []
            self.status = DropCalStatus()

    def _run_job(self) -> None:
        worker = self.worker
        results: list[tuple[float, float]] = []
        logged = False
        settings = self._settings
        try:
            self._update(phase=Phase.MOVING, message="Closing the gripper and homing...")
            worker.gripper(close=True)
            worker.home()
            total = len(self._points)
            level = settings.level if self._custom_level is None else self._custom_level
            for number, (x, y, plan, *_) in enumerate(self._points, start=1):
                try:
                    result = self._run_point(number, total, x, y, plan, level,
                                             settings.safe_height_mm - settings.stop_height_mm)
                except ROBOT_ERRORS as exc:
                    log.error("Failed at point %d (%s). Stopping; run it again once it's "
                              "clear and it carries on from here.", number, exc)
                    worker.stop_requested()
                    self._update(phase=Phase.FAILED, message=f"Failed at point {number}: {exc}")
                    return
                if result is not None:
                    results.append(result)
                    logged = True
                    self._update(results=tuple(results))
                if self._finish_after_point and number < total:
                    log.info("Drop calibration ended after point %d of %d.", number, total)
                    break
            else:
                log.info("All points done.")
            self._update(phase=Phase.DONE, message="Done. Plan again to add more points.")
        except Aborted:
            self._update(phase=Phase.CANCELLED,
                         message="Stopped. The arm was left where it is.")
            raise
        except ROBOT_ERRORS as exc:
            log.error("Drop calibration could not start: %s", exc)
            worker.stop_requested()
            self._update(phase=Phase.FAILED, message=f"Could not start: {exc}")
        except Exception as exc:
            self._update(phase=Phase.FAILED, message=f"Unexpected error: {exc}")
            raise
        finally:
            self.held.drop()
            summary = summarize(results)
            if summary:
                log.info("%s", summary)
            self._update(summary=summary, height_mm=None, warning="")
            if logged:
                self._finished()

    def _move_to(self, pose: list[float], speed: float) -> None:
        rbt = self.worker.rbt
        self.worker.run_motion(lambda: rbt.move_l(pose, frame="WRF", speed=speed,
                                                  accel=MOVE_ACCEL, wait=False),
                               MOVE_TIMEOUT_S)

    def _move_j(self, angles: list[float]) -> None:
        rbt = self.worker.rbt
        self.worker.run_motion(lambda: rbt.move_j(angles, speed=self._settings.move_speed,
                                                  accel=MOVE_ACCEL,
                                                  wait=False), MOVE_TIMEOUT_S)

    def _go_home(self) -> None:
        """Back to the home pose by a slow joint move, rather than the controller's
        home command at full speed."""
        self._move_j(HOME_ANGLES)

    def _settled_pose(self) -> list[float] | None:
        """The pose once a jog has run out."""
        rbt = self.worker.rbt
        clear_cartesian_stream(rbt)
        return rbt.pose(frame="WRF")

    def _run_point(self, number: int, total: int, x: float, y: float, plan: Plan,
                   level: int, stop_drop: float) -> tuple[float, float] | None:
        """Run one point; the camera's position and angle error, if it saw the block."""
        worker, rbt = self.worker, self.worker.rbt
        z_plane = np.asarray(self._calibration["table_z_plane"], dtype=float)
        angles = plan.angles
        log.info("Point %d/%d: X=%.1f Y=%.1f  %s", number, total, x, y, plan.describe())
        self._update(phase=Phase.MOVING, point=number, message=f"Point {number}/{total}: "
                     "moving above it", height_mm=None, warning="", measured=0)
        self._move_j(angles)
        safe_pose = rbt.pose(frame="WRF")
        if safe_pose is None:
            raise TimeoutError("pose unavailable above the point")

        def go_to_stop() -> None:
            # Arriving high keeps the gripper clear of anything on the table on its way.
            self._move_j(angles)
            self._move_to([*safe_pose[:2], safe_pose[2] - stop_drop, *safe_pose[3:]],
                          self._settings.slow_speed)

        def rehome(limit_switches: bool) -> None:
            if limit_switches:
                log.info("Re-referencing the joints...")
                worker.run_motion(lambda: rbt.home(calibrate=True), HOME_TIMEOUT_S)
            else:
                log.info("Homing...")
                self._go_home()
            go_to_stop()

        go_to_stop()
        below = f" onto {level} cube(s) placed under it" if level else ""
        floor_z = table_z(z_plane, x, y) + level * CUBE_SIDE_MM - FLOOR_BELOW_TABLE_MM
        release = self._lower_by_hand(f"Point {number}/{total}: lower the block{below}",
                                      floor_z, safe_pose[2], rehome)
        if release is None:
            log.info("Skipped; keeping the block.")
            self._update(phase=Phase.MOVING, message="Skipped; taking the block home.",
                         height_mm=None)
            pose = rbt.pose(frame="WRF")
            if pose is not None:
                self._move_to([*pose[:2], safe_pose[2], *pose[3:]], self._settings.slow_speed)
            self._move_to(safe_pose, self._settings.slow_speed)
            self._go_home()
            return None

        self._update(phase=Phase.RELEASING, message="Releasing and homing out of view...",
                     height_mm=None)
        worker.gripper(close=False)
        self._move_to([*release[:2], safe_pose[2], *release[3:]], self._settings.slow_speed)
        self._go_home()

        found = self._measure_until_found((release[0], release[1]), level)
        result = None
        if found is not None:
            (cx, cy, yaw, top_px_x, top_px_y, fit_error_px,
             raw_samples, raw_crops) = found
            stamp = timestamp()
            observation_id = uuid.uuid4().hex
            observation_dir = self._profile.csv.parent / "drop_observations" / observation_id
            calibration = self._calibration or {}
            snapshot = {
                "schema": 1,
                "created_utc": calibration.get("created_utc"),
                "updated_utc": calibration.get("updated_utc"),
                "dictionary": calibration.get("dictionary"),
                "image_size": calibration.get("image_size"),
                "pixel_to_robot_xy": calibration.get("pixel_to_robot_xy"),
                "table_z_plane": calibration.get("table_z_plane"),
                "camera_model": {"focal_px_at_1280": FOCAL_PX,
                                 "cube_side_mm": CUBE_SIDE_MM},
                "markers": [{key: marker.get(key) for key in
                             ("id", "image_xy", "robot_xyz_mm")}
                            for marker in calibration.get("markers", [])],
                "quality": {key: calibration.get(key) for key in
                            ("touch_rms_mm", "corner_rms_mm", "table_z_rms_mm")},
            }
            # Validate the observation and snapshot payload before writing image
            # files, so a serialization problem cannot leave an orphaned crop set.
            raw_samples_json = json.dumps(_json_safe(raw_samples), separators=(",", ":"),
                                          allow_nan=False)
            snapshot_json = json.dumps(_json_safe(snapshot), separators=(",", ":"),
                                       allow_nan=False)
            try:
                observation_dir.mkdir(parents=True, exist_ok=False)
                for index, crop in enumerate(raw_crops):
                    ok, encoded = cv2.imencode(
                        ".jpg", crop, [cv2.IMWRITE_JPEG_QUALITY, 92])
                    if ok:
                        image_path = observation_dir / f"sample_{index:03d}.jpg"
                        temporary_image = image_path.with_suffix(".jpg.tmp")
                        temporary_image.write_bytes(encoded.tobytes())
                        temporary_image.replace(image_path)
                        raw_samples[index]["crop_file"] = str(
                            image_path.relative_to(self._profile.csv.parent))
            except OSError as exc:
                log.warning("Could not save raw camera crops for this drop: %s", exc)
            raw_samples_json = json.dumps(_json_safe(raw_samples), separators=(",", ":"),
                                          allow_nan=False)
            if append_rows(self._profile.csv, [
                (stamp, *release, "robot", level),
                (stamp, cx, cy, table_z(z_plane, cx, cy), "", yaw, "", "camera", level,
                 top_px_x, top_px_y, fit_error_px, len(raw_samples), raw_samples_json,
                 snapshot_json),
            ]):
                self._updated()
                error = math.dist((cx, cy), release[:2])
                commanded = released_angle(plan, release)
                angle_error = (yaw - commanded + 45.0) % 90.0 - 45.0
                result = error, angle_error
                log.info("Released at X=%.1f Y=%.1f; camera top center (%.1f, %.1f px), "
                         "map error %.1f mm, fit %.2f px; angle %.1f deg vs %.1f (%+.1f). Logged.",
                         release[0], release[1], top_px_x, top_px_y, error, fit_error_px,
                         yaw, commanded, angle_error)

        return result

    def _lower_by_hand(self, label: str, floor_z: float, lift_z: float,
                       rehome: Callable[[bool], None]) -> list[float] | None:
        """Let the user drive the arm down; the release pose, or None to skip."""
        worker, rbt = self.worker, self.worker.rbt
        speed_index = LOWER_SPEEDS.index(5.0)
        self.held.drop()
        self._drain()
        moving = None
        warning = ""
        while True:
            worker.check_abort()
            pose = rbt.pose(frame="WRF")
            height = pose[2] - (floor_z + FLOOR_BELOW_TABLE_MM) if pose else None
            speed = LOWER_SPEEDS[speed_index]
            self._update(phase=Phase.LOWERING, message=label, height_mm=height, speed=speed,
                         warning=warning)
            command = self._next_command(timeout=1.0 / LOOP_HZ)
            if command == "slower":
                speed_index = max(0, speed_index - 1)
            elif command == "faster":
                speed_index = min(len(LOWER_SPEEDS) - 1, speed_index + 1)
            if command in ("open", "close"):
                self.held.drop()
                moving = None
                self._settled_pose()
                try:
                    set_gripper(rbt, close=command == "close")
                except GripperError as exc:
                    log.error("Gripper failed: %s", exc)
                continue
            if command in ("home", "limit_home"):
                self.held.drop()
                moving = None
                at = self._settled_pose()
                # Going home from low would drag the block, and the limit-switch
                # sequence ignores everything in its way.
                if at is None or not lifts_straight_up(rbt.angles(), at, lift_z):
                    warning = "Can't lift straight up from here to home: turn back first"
                    log.warning("%s", warning)
                    continue
                warning = ""
                self._update(phase=Phase.MOVING, message="Homing, then back to this point...",
                             height_mm=None, warning="")
                self._move_to([*at[:2], max(at[2], lift_z), *at[3:]], self._settings.slow_speed)
                rehome(command == "limit_home")
                self.held.drop()
                self._drain()
                continue
            if command in ("enter", "skip"):
                self.held.drop()
                release = self._settled_pose()
                if command == "skip":
                    return None
                if release is None:
                    log.warning("Pose unavailable; try again.")
                    continue
                # After letting go the arm has to rise straight up, which it can't
                # from every pose near the table outside the green area.
                if lifts_straight_up(rbt.angles(), release, lift_z):
                    return release
                warning = "Can't lift straight up from here, still holding: turn back or skip"
                log.warning("%s", warning)
                continue
            active = self.held.active((*LOWER_KEYS, *ROTATE_KEYS))
            if active == "q" and pose is not None and pose[2] - speed * COAST_S <= floor_z:
                active = None
            if active != moving:
                moving = active
                if active:
                    clear_cartesian_stream(rbt)
            if active in LOWER_KEYS:
                direction = -1.0 if active == "q" else 1.0
                rbt.jog_l("WRF", "Z", direction * speed / LINEAR_MAX_MM_S,
                          duration=JOG_DURATION, accel=JOG_ACCEL)
            elif active:
                axis, direction, frame = JOG_KEYS[active]
                rbt.jog_l(frame, axis, direction * speed / ANGULAR_MAX_DEG_S,
                          duration=JOG_DURATION, accel=JOG_ACCEL)

    def _measure(self, near_xy: tuple[float, float],
                 level: int) -> tuple[float, float, float, float, float, float,
                                      list[dict], list[np.ndarray]] | None:
        request = Measurement(near_xy, level, MEASURE_SAMPLES, MEASURE_TIMEOUT_S)
        self._measure_with(request)
        try:
            # Generous: the vision thread starts the clock once frames arrive.
            for _ in range(int((MEASURE_TIMEOUT_S + 10.0) * LOOP_HZ)):
                if request.done.wait(1.0 / LOOP_HZ):
                    return request.result
                self.worker.check_abort()
                self._update(measured=len(request.xy))
            log.warning("No camera frames arrived to measure the block.")
            return None
        finally:
            self._measure_with(None)

    def _measure_until_found(self, near_xy: tuple[float, float],
                             level: int) -> tuple[float, float, float, float, float, float,
                                                  list[dict], list[np.ndarray]] | None:
        while True:
            self._update(phase=Phase.MEASURING, message="Measuring the block...", measured=0)
            found = self._measure(near_xy, level)
            if found is not None:
                return found
            log.warning("Block not seen clearly. Enter: try again, S: don't log this point.")
            self._update(phase=Phase.MEASURE_FAILED,
                         message="Block not seen clearly: Enter to try again, S to skip logging")
            self._drain()
            while True:
                self.worker.check_abort()
                command = self._next_command(timeout=1.0 / LOOP_HZ)
                if command == "enter":
                    break
                if command == "skip":
                    return None
