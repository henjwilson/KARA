"""The station: one camera, one robot worker, one vision thread, one set of
settings, and the commands the GUI and the keyboard send to them.

Commands return at once; anything slow runs on the robot worker (motion and
IK), the vision thread (calibration and the table map) or a short helper
thread (queries on the control client). Nothing moves until motion is
enabled and the user asks for it.
"""

from __future__ import annotations

import json
import logging
import queue
import shutil
import threading
import time
from collections.abc import Callable
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

import core  # noqa: F401  (puts OpenCV/ on the import path)
from core.calibration import (
    TableCalibrator,
    calibration_info,
    save_pose,
    save_yellow,
)
from core.camera import CameraSession, open_capture
from core.drop_calibration import (
    COMMANDS,
    MEASURE_SAMPLES,
    RUNNING_PHASES,
    DropCalibration,
    Phase,
)
from core.drop_profiles import DEFAULT, DropProfiles
from core.jogging import JOG_KEYS, SPEED_STEP, HeldKeys
from core.robot import (
    RobotWorker,
    ServerControl,
    StatusPoller,
    StopSender,
    apply_tool,
    describe_pose,
)
from core.seek import Seek, Visits
from core.settings import LIMITS, DataPaths, SettingError, SettingsStore
from core.state import StationState
from core.vision import Measurement, Vision, draw_hud
from core.voice import Voice
from cube_pose import CUBE_SIDE_MM
from placement import heading_window, plan_pick, preferred_heading, table_z
from table_map import CALIBRATION_FRAMES, calibrate, refine_calibration

log = logging.getLogger(__name__)

# Seconds the second press of T or M has to arrive in.
CONFIRM_WINDOW_S = 3.0
SHUTDOWN_JOIN_S = 3.0


class Station:
    def __init__(self, store: SettingsStore, paths: DataPaths | None = None,
                 open_camera: Callable = open_capture, camera_controls: bool = True) -> None:
        self.store = store
        self.settings = store.settings
        self.paths = paths = paths or DataPaths()
        self.drop_profiles = DropProfiles(paths.coords_csv, paths.drop_profiles)
        try:
            self.drop_profiles.select(self.settings.drop.profile)
        except ValueError as exc:
            log.warning("Calibration profile '%s' not found (%s); using %s.",
                        self.settings.drop.profile, exc, DEFAULT)
            self.settings.drop.profile = DEFAULT
            store.save()
        self.profile = self.drop_profiles.status()
        self._profile_lock = threading.Lock()
        apply_tool()
        self.held = HeldKeys()
        self.worker = RobotWorker(self.settings.jog, self.held)
        self.stopper = StopSender(self.worker)
        self.poller = StatusPoller(self.worker, self.settings.connection)
        self.server = ServerControl()
        self.camera = CameraSession(open_camera, camera_controls)
        self.vision = Vision(self.settings.vision, paths, self.drop_profiles)
        self.visits = Visits(self.settings.seek)
        self.seek = Seek(self.worker, store, self.visits)
        self.table_calibrator = TableCalibrator()
        self.drop_cal = DropCalibration(self.worker, self.held, paths, self.drop_profiles,
                                        measure=self._hand_measurement,
                                        finished=self.reload,
                                        updated=self._refresh_saved_drop_points)
        self.calibration = calibration_info(paths.calibration, self.drop_profiles.active)
        self.reach_result = ""
        self.voice = Voice(self, self.settings.voice, paths.speech_model)
        self._closing = threading.Event()
        self._requests: queue.SimpleQueue[Callable[[tuple[int, int]], None]] = queue.SimpleQueue()
        self._frame_size: tuple[int, int] | None = None
        self._view_lock = threading.Lock()
        self._view: np.ndarray | None = None
        self._frame: np.ndarray | None = None
        self._view_id = 0
        self._vision_thread = threading.Thread(target=self._vision_loop, name="vision",
                                               daemon=True)
        self._confirm_key: str | None = None
        self._confirm_until = 0.0
        self._confirm_prompt = ""

    # -- Lifecycle ------------------------------------------------------------------------

    def start(self) -> None:
        """Start the threads and the camera, and connect if a server is up.
        Nothing moves."""
        self.worker.start()
        self.stopper.start()
        self.poller.start()
        self._vision_thread.start()
        self.voice.start()
        self.start_camera()
        if self.settings.connection.auto_connect:
            self.connect()

    def close(self) -> None:
        """Stop the arm, then shut everything down in order."""
        if self._closing.is_set():
            return
        log.info("Shutting down...")
        self._closing.set()
        self.voice.close()
        self.worker.seeking = False
        self.table_calibrator.cancel()
        self.worker.motion_enabled = False
        if self.worker.busy or (self.worker.jogger is not None and self.worker.jogger.moving):
            self.worker.stop_motion()
            self._send_stop()
        self.worker.closing.set()
        self.worker.join(timeout=SHUTDOWN_JOIN_S)
        self.stopper.closing.set()
        self.poller.closing.set()
        self.stopper.join(timeout=SHUTDOWN_JOIN_S)
        self.poller.join(timeout=SHUTDOWN_JOIN_S)
        self._vision_thread.join(timeout=SHUTDOWN_JOIN_S)
        self.camera.close()
        if self.worker.connected:
            self._send_stop()
        self.worker.disconnect()
        self.server.stop()
        self.store.save()
        log.info("Stopped. Connection closed.")

    def _send_stop(self) -> None:
        control = self.worker.control
        if control is None:
            return
        try:
            control.stop()
        except (TimeoutError, RuntimeError, OSError) as exc:
            log.error("STOP could not be sent: %s", exc)

    def _helper(self, name: str, run: Callable[[], None]) -> None:
        """Run a short query off the GUI thread, logging any failure."""
        def target() -> None:
            try:
                run()
            except Exception:
                log.exception("%s failed", name)
        threading.Thread(target=target, name=name, daemon=True).start()

    # -- Vision thread ----------------------------------------------------------------------

    def _on_vision_thread(self, request: Callable[[tuple[int, int]], None]) -> None:
        """Run ``request(frame_size)`` on the vision thread, between frames."""
        self._requests.put(request)

    def _run_requests(self) -> None:
        size = self._frame_size
        if size is None:
            return
        while True:
            try:
                request = self._requests.get_nowait()
            except queue.Empty:
                return
            try:
                request(size)
            except Exception:
                log.exception("Vision request failed")

    def _vision_loop(self) -> None:
        last_id = 0
        while not self._closing.is_set():
            frame_id, frame = self.camera.wait_frame(last_id, timeout=0.2)
            # Only a new frame counts: tracking, calibration and seek all count frames.
            fresh = frame is not None and frame_id != last_id
            if fresh:
                last_id = frame_id
                size = (int(frame.shape[1]), int(frame.shape[0]))
                if size != self._frame_size:
                    self._frame_size = size
                    self._reload(size)
            self._run_requests()
            if not fresh:
                continue
            try:
                view = self._process(frame)
            except Exception:
                log.exception("Vision processing failed on a frame")
                view = frame
            with self._view_lock:
                self._view, self._frame = view, frame
                self._view_id = frame_id

    def _process(self, frame: np.ndarray) -> np.ndarray:
        seek = self.settings.seek
        busy = self.worker.busy
        view, target, detections = self.vision.process(
            frame, busy, tuple(seek.colors), self.visits.done, self.visits.seen,
            seek.pick_stacked)
        averaged = self.table_calibrator.feed(detections)
        if averaged is not None:
            self._calibrate(averaged)
        correction = self.vision.correction
        if self.worker.seeking and not busy and correction is not None:
            if target is not None:
                self.seek.go_pick(target, correction)
            elif self.seek.out_of_blocks():
                self.voice.announce("No blocks left to pick. Seek ended.")
        if self.settings.vision.show_hud:
            draw_hud(view, self.hud_lines())
        return view

    def latest_view(self) -> tuple[int, np.ndarray | None]:
        with self._view_lock:
            return self._view_id, self._view

    def _reload(self, size: tuple[int, int]) -> None:
        # The counts first, so they are current by the time the new correction shows.
        self._read_profile()
        self.vision.load(size)

    def _read_profile(self) -> None:
        """Read what the active profile holds, for display."""
        with self._profile_lock:
            profile = self.drop_profiles.active
            calibration = calibration_info(self.paths.calibration, profile)
            status = self.drop_profiles.status()
            if self.drop_profiles.active is profile:
                self.calibration, self.profile = calibration, status

    def reload(self) -> None:
        """Reload the calibration, reach map and drop correction from disk."""
        self._on_vision_thread(self._reload)

    def _hand_measurement(self, request: Measurement | None) -> None:
        self.vision.measurement = request

    def _refresh_saved_drop_points(self) -> None:
        self._on_vision_thread(lambda _size: self.vision.refresh_saved_drop_points())

    # -- State -----------------------------------------------------------------------------

    def state(self) -> StationState:
        worker = self.worker
        visited, unreachable = self.visits.counts
        return StationState(
            mode=self.mode(), camera=self.camera.status, vision=self.vision.status,
            robot=self.poller.status, drop=self.drop_cal.status,
            calibration=self.calibration, profile=self.profile, connected=worker.connected,
            motion_enabled=worker.motion_enabled, busy=worker.busy, job=worker.job_name,
            stopping=worker.stopping, seeking=worker.seeking, seek_target=self.seek.target,
            visited=visited, unreachable=unreachable, picked=self.seek.picked,
            failed_picks=self.seek.failed, table_calibrating=self.table_calibrator.active,
            table_progress=self.table_calibrator.progress, confirm_prompt=self.confirm_prompt(),
            server=self.server.state, reach_result=self.reach_result, voice=self.voice.status)

    def confirm_prompt(self) -> str:
        return self._confirm_prompt if time.monotonic() < self._confirm_until else ""

    def mode(self) -> str:
        worker = self.worker
        if self.table_calibrator.active:
            return (f"CALIBRATING {self.table_calibrator.progress}/{CALIBRATION_FRAMES}: "
                    "all 4 markers must be clear")
        if worker.stopping:
            return "STOPPED: arm holding while the move is cancelled"
        prompt = self.confirm_prompt()
        if prompt:
            return prompt
        if self.drop_cal.active:
            return f"DROP CALIBRATION: {self.drop_cal.phase.value}"
        if worker.seeking:
            dry = " (dry run)" if self.settings.seek.dry_run else ""
            return f"SEEK{dry} {'moving' if worker.busy else 'searching'}"
        if worker.busy:
            return f"BUSY: {worker.job_name}"
        if not worker.connected:
            return "NO ROBOT"
        if not worker.motion_enabled:
            return "MOTION LOCKED"
        return "JOG"

    def hud_lines(self) -> list[str]:
        lines = [self.mode()]
        drop = self.drop_cal.status
        if self.drop_cal.active:
            lines.append(drop.message)
            if drop.phase == Phase.LOWERING:
                height = "?" if drop.height_mm is None else f"{drop.height_mm:6.1f}"
                lines.append(f"TCP {height} mm above where it meets the table   "
                             f"{drop.speed:g} mm/s or deg/s")
                lines.append(drop.warning or "Hold Q E  J L  I K  U O   [ ] speed   H home  "
                             "G limit switches   V open  B close   Enter release  S skip")
            elif drop.phase == Phase.MEASURING:
                lines.append(f"Measuring block: {drop.measured}/{MEASURE_SAMPLES}")
        return lines

    # -- Settings -----------------------------------------------------------------------

    def set_setting(self, key: str, value) -> str:
        """Change a setting; the reason it was refused, or empty if it was taken."""
        try:
            self.store.set(key, value)
        except SettingError as exc:
            log.warning("%s", exc)
            return str(exc)
        section, name = key.split(".")
        if section == "vision" and name in ("dictionary", "confirm_frames", "max_jump_px",
                                            "yaw_stable_deg", "yaw_min_agreement"):
            self._on_vision_thread(lambda _size: self.vision.apply_settings())
        elif key == "vision.drop_pairs":
            self.reload()
        elif key in ("jog.frame", "jog.rx_free") and self.worker.jogger is not None:
            self.worker.jogger.restart()
        return ""

    def step_jog(self, name: str, step: float) -> None:
        key = f"jog.{name}"
        value = round(self.store.get(key) + step, 2)
        low, high = LIMITS[key]
        self.set_setting(key, min(high, max(low, value)))
        log.info("Jog %s: %.2f", name, self.store.get(key))

    # -- Stop and the motion interlock --------------------------------------------------------

    def stop(self) -> None:
        """Software STOP: halt the arm where it is and end every workflow.
        This is not an emergency stop; the controller stays powered."""
        self.worker.seeking = False
        self.table_calibrator.cancel()
        self.worker.stop_motion()
        log.warning("STOP.")

    def set_motion_enabled(self, enabled: bool) -> None:
        if enabled == self.worker.motion_enabled:
            return
        if enabled and not self.worker.connected:
            log.warning("Connect to the robot before allowing motion.")
            return
        self.worker.motion_enabled = enabled
        if enabled:
            # A key already held doesn't start a jog; it needs a fresh press.
            self.held.drop()
            log.info("Motion enabled.")
            return
        log.info("Motion locked.")
        if self.worker.busy:
            self.stop()

    # -- Robot -----------------------------------------------------------------------------

    def connect(self) -> None:
        connection = self.settings.connection
        self.worker.submit("Connecting",
                           lambda: self.worker.connect(connection.host, connection.port),
                           motion=False)

    def disconnect(self) -> None:
        if self.worker.busy:
            log.warning("Stop the arm before disconnecting.")
            return
        self.worker.motion_enabled = False
        self.worker.submit("Disconnecting", self.worker.disconnect, motion=False)

    def home(self, calibrate_joints: bool = False) -> None:
        if self._seek_blocks("home"):
            return
        worker = self.worker
        worker.submit("Calibrated homing" if calibrate_joints else "Homing",
                      lambda: worker.home(calibrate_joints=calibrate_joints))

    def gripper(self, close: bool) -> None:
        if self._seek_blocks("work the gripper"):
            return
        worker = self.worker
        worker.submit("Closing gripper" if close else "Opening gripper",
                      lambda: worker.gripper(close=close))

    def wave(self) -> None:
        if self._seek_blocks("wave"):
            return
        self.worker.submit("Waving", self.worker.wave)

    def _seek_blocks(self, action: str) -> bool:
        if self.worker.seeking:
            log.warning("End seek or press Space before you %s.", action)
            return True
        return False

    def print_pose(self) -> None:
        control = self.worker.control
        if control is None:
            log.warning("Not connected to the robot.")
            return

        def read() -> None:
            pose = control.pose(frame="WRF")
            if pose is None:
                log.warning("Pose unavailable.")
            else:
                log.info("%s", describe_pose(pose))
        self._helper("read-pose", read)

    def save_pose(self) -> None:
        control = self.worker.control
        if control is None:
            log.warning("Not connected to the robot.")
            return

        def save() -> None:
            pose = control.pose(frame="WRF")
            if pose is None:
                log.warning("Pose unavailable; nothing saved.")
            else:
                save_pose(self.paths.coords_csv, pose)
        self._helper("save-pose", save)

    def save_yellow(self) -> None:
        save_yellow(self.paths.coords_csv, self.vision.blocks, self.vision.calibration)

    # -- Seek ----------------------------------------------------------------------------

    def start_seek(self) -> None:
        if self.worker.seeking:
            return
        if self.drop_cal.active or self.table_calibrator.active:
            log.warning("Finish calibrating before seeking.")
            return

        def begin(size: tuple[int, int]) -> None:
            self._reload(size)
            self.seek.start(self.vision.correction, self.vision.tracker.tracks.clear)
        if self._frame_size is None:
            log.warning("Seek needs the camera running.")
            return
        self._on_vision_thread(begin)

    def end_seek(self) -> None:
        self.seek.end()

    def toggle_seek(self) -> None:
        if self.worker.seeking:
            self.end_seek()
        else:
            self.start_seek()

    def workflow(self) -> str:
        """How the running workflow would be ended, or empty if none is."""
        if self.worker.seeking:
            return "End seek"
        phase = self.drop_cal.phase
        if phase in RUNNING_PHASES:
            return "Finish after this point"
        if phase == Phase.READY:
            return "Discard drop plan"
        if self.table_calibrator.active:
            return "Cancel calibration"
        if self.worker.job_name == "Building reach map":
            return "Cancel reach map"
        return ""

    def end_workflow(self) -> str:
        """End the running workflow gracefully: the step under way finishes.
        What was done, or empty if nothing was running."""
        ended = self.workflow()
        actions = {"End seek": self.end_seek,
                   "Finish after this point": self.finish_drop_calibration,
                   "Discard drop plan": self.reset_drop_calibration,
                   "Cancel calibration": self.cancel_table_calibration,
                   "Cancel reach map": self.cancel_job}
        if ended:
            actions[ended]()
        return ended

    # -- Table calibration ------------------------------------------------------------------

    def calibrate_table(self) -> None:
        if self.worker.seeking or self.worker.busy:
            log.warning("Stop the arm before calibrating.")
            return
        if self._frame_size is None:
            log.warning("Calibrating needs the camera running.")
            return
        self.table_calibrator.start()
        log.info("Calibrating the table: keep all four markers in view and clear.")

    def cancel_table_calibration(self) -> None:
        if self.table_calibrator.active:
            self.table_calibrator.cancel()
            log.info("Table calibration cancelled; the saved calibration is unchanged.")

    def _previous_map(self) -> dict | None:
        """The table map about to be replaced, whose drop pairs must be stored."""
        try:
            data = json.loads(self.paths.calibration.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return None
        return data if data.get("version") == 3 else None

    def _calibrate(self, averaged: dict) -> None:
        vision = self.settings.vision
        try:
            previous = self._previous_map()
            # Default's pairs are stored by the calibration itself, in its file.
            calibrate(self._frame_size, averaged, self.paths.calibration, vision.dictionary,
                      vision.marker_size_mm or None, self.paths.coords_csv)
        except (ValueError, OSError) as exc:
            log.error("Calibration failed: %s", exc)
            return
        if previous is not None:
            self.drop_profiles.store_pairs(previous)
        self.vision.calibration_reset()
        self._reload(self._frame_size)

    def refine_calibration(self) -> None:
        if self.worker.seeking or self.worker.busy:
            log.warning("Stop the arm before refining the calibration.")
            return

        def refine(size: tuple[int, int]) -> None:
            try:
                previous = self._previous_map()
                refine_calibration(self.paths.calibration, self.paths.coords_csv)
            except (ValueError, OSError, KeyError) as exc:
                log.error("Refine failed: %s", exc)
                return
            if previous is not None:
                self.drop_profiles.store_pairs(previous)
            self._reload(size)
        self._on_vision_thread(refine)

    # -- Drop calibration -----------------------------------------------------------------

    def plan_drop_calibration(self) -> None:
        if self.worker.seeking or self.worker.busy:
            log.warning("Stop the arm before drop calibrating.")
            return
        self.drop_cal.plan(self.vision.calibration, self.store.snapshot("drop"))

    def plan_custom_drop_calibration(self) -> None:
        """Plan three drop headings at the one stable yellow block in view."""
        if self.worker.seeking or self.worker.busy:
            log.warning("Stop the arm before drop calibrating.")
            return
        blocks = [block for block in self.vision.status.blocks
                  if block.color == "yellow" and block.steady]
        if len(blocks) != 1:
            log.warning("Custom point needs exactly one stable yellow block in the camera view; "
                        "found %d.", len(blocks))
            return
        block = blocks[0]
        self.drop_cal.plan_custom(self.vision.calibration, self.store.snapshot("drop"),
                                  block.x, block.y, block.level)

    def run_drop_calibration(self) -> None:
        self.drop_cal.run()

    def drop_command(self, name: str) -> None:
        self.drop_cal.command(name)

    def finish_drop_calibration(self) -> None:
        self.drop_cal.finish_after_point()

    def cancel_drop_calibration(self) -> None:
        """Stop drop calibration at once, leaving the arm where it is."""
        if self.drop_cal.phase == Phase.READY:
            self.drop_cal.reset()
        elif self.drop_cal.active:
            self.stop()

    def reset_drop_calibration(self) -> None:
        self.drop_cal.reset()

    def _profiles_locked(self, doing: str) -> bool:
        """True, with a warning, if the profile can't change now: a plan or a
        run, seek or a table calibration is using it."""
        if (self.worker.busy or self.worker.seeking or self.table_calibrator.active
                or self.drop_cal.phase in (Phase.PLANNING, *RUNNING_PHASES)):
            log.warning("Stop the arm and finish calibrating before %s calibration profiles.",
                        doing)
            return True
        return False

    def _activate(self, name: str) -> None:
        """Make ``name`` (already selected) the profile everything uses, and remember it."""
        self.drop_cal.reset()
        self.settings.drop.profile = name
        self.store.save()
        self._helper("read-profile", self._read_profile)
        self.reload()

    def select_drop_profile(self, name: str) -> None:
        """Use profile ``name``'s measurements for M M and seek from now on."""
        if name == self.drop_profiles.active.name or self._profiles_locked("switching"):
            return
        try:
            profile = self.drop_profiles.select(name)
        except ValueError as exc:
            log.warning("Could not load calibration profile: %s", exc)
            return
        self._activate(profile.name)
        log.info("Calibration profile '%s' loaded from %s.", profile.name, profile.csv)

    def create_drop_profile(self, name: str) -> None:
        """A new, empty profile, made the active one."""
        if self._profiles_locked("creating"):
            return
        try:
            profile = self.drop_profiles.create(name)
            self.drop_profiles.select(profile.name)
        except (ValueError, OSError) as exc:
            log.warning("Could not create calibration profile: %s", exc)
            return
        self._activate(profile.name)
        log.info("Created calibration profile '%s' in %s, with no measurements.",
                 profile.name, profile.csv.parent)

    def save_drop_profile(self) -> None:
        """Write the active profile's files and remember it as the one to load.
        Measurements are saved to it as they are taken."""
        try:
            profile = self.drop_profiles.save()
        except OSError as exc:
            log.warning("Could not save calibration profile: %s", exc)
            return
        self.settings.drop.profile = profile.name
        self.store.save()
        self._helper("read-profile", self._read_profile)
        log.info("Saved calibration profile '%s' (%s).", profile.name, profile.csv)

    def rename_drop_profile(self, name: str) -> None:
        if self._profiles_locked("renaming"):
            return
        old = self.drop_profiles.active.name
        try:
            profile = self.drop_profiles.rename(old, name)
        except (ValueError, OSError) as exc:
            log.warning("Could not rename calibration profile: %s", exc)
            return
        self._activate(profile.name)
        log.info("Renamed calibration profile '%s' to '%s'.", old, profile.name)

    def delete_drop_profile(self) -> None:
        """Delete the active profile and its measurements, and go back to Default."""
        if self._profiles_locked("deleting"):
            return
        name = self.drop_profiles.active.name
        try:
            self.drop_profiles.delete(name)
        except (ValueError, OSError) as exc:
            log.warning("Could not delete calibration profile: %s", exc)
            return
        self._activate(DEFAULT)
        log.info("Deleted calibration profile '%s'; %s is active.", name, DEFAULT)

    # -- Workspace ----------------------------------------------------------------------------

    def build_reach_map(self) -> None:
        if self.worker.seeking or self.worker.busy:
            log.warning("Stop the arm before building the reach map.")
            return
        if not self.paths.calibration.is_file():
            log.warning("The reach map needs the table calibration's height; calibrate first.")
            return
        paths = self.paths

        def build() -> None:
            from reach_map import build
            if paths.reach_map.is_file():
                backup = paths.reach_map.with_name(paths.reach_map.stem + ".previous.npz")
                shutil.copy2(paths.reach_map, backup)
                log.info("The current reach map is kept as %s until the new one is saved.",
                         backup.name)
            log.info("Building the reach map; this takes several minutes.")
            if build(paths.calibration, paths.reach_map, should_stop=lambda: self.worker.aborting):
                self.reload()
        self.worker.submit("Building reach map", build, motion=False)

    def cancel_job(self) -> None:
        """End a job that doesn't move the arm, such as the reach map build."""
        self.worker.cancel()

    def check_reach(self, x: float, y: float, level: int, yaw: float | None) -> None:
        """Log whether the gripper reaches (x, y) vertically, and how it would
        grip a block turned ``yaw`` there."""
        calibration = self.vision.calibration
        if calibration is None:
            log.warning("Checking reach needs the table calibration.")
            return
        z_plane = np.asarray(calibration["table_z_plane"], dtype=float)
        safe_height = self.settings.seek.safe_height_mm

        def check() -> None:
            table = table_z(z_plane, x, y) + level * CUBE_SIDE_MM
            low, width = heading_window(x, y, table, safe_height)
            where = f"X={x:.0f} Y={y:.0f} level {level}"
            if width < 0:
                lines = [f"{where}: the gripper can't reach the table vertically here."]
            else:
                lines = [f"{where}: vertical over {width:.0f} deg of headings ({low:.0f} to "
                         f"{low + width:.0f}); seek turns the gripper to "
                         f"{preferred_heading(x, y, table, safe_height):.0f}."]
            if yaw is not None:
                plan = plan_pick(x, y, table, safe_height, yaw)
                lines.append(f"A block turned {yaw:.0f} deg there can't be gripped."
                             if plan is None else
                             f"A block turned {yaw:.0f} deg there is gripped with "
                             f"{plan.describe()}")
            self.reach_result = "\n".join(lines)
            for line in lines:
                log.info("%s", line)
        self.reach_result = "Checking..."
        if not self.worker.submit("Checking reach", check, motion=False):
            self.reach_result = ""

    # -- Camera ---------------------------------------------------------------------------------

    def start_camera(self) -> None:
        camera = self.settings.camera
        self.camera.start(camera.device, camera.width, camera.height)

    def stop_camera(self) -> None:
        if self.drop_cal.active:
            log.warning("Drop calibration needs the camera; stop it first.")
            return
        self.table_calibrator.cancel()
        self.end_seek()
        self.camera.stop()

    def restart_camera(self) -> None:
        if self.drop_cal.active:
            log.warning("Drop calibration needs the camera; stop it first.")
            return
        self.camera.stop()
        self.start_camera()

    def toggle_auto_exposure(self) -> None:
        self.camera.set_auto_exposure(not self.camera.status.auto_exposure)

    def toggle_auto_focus(self) -> None:
        self.camera.set_auto_focus(not self.camera.status.auto_focus)

    def snapshot(self) -> list[Path]:
        """Save the latest camera frame and the annotated view as PNGs."""
        with self._view_lock:
            frame, view = self._frame, self._view
        if frame is None:
            log.warning("No camera frame to save.")
            return []
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        self.paths.snapshots.mkdir(parents=True, exist_ok=True)
        saved = []
        for suffix, image in (("", frame), ("-view", view)):
            path = self.paths.snapshots / f"kara-{stamp}{suffix}.png"
            if image is not None and cv2.imwrite(str(path), image):
                saved.append(path)
        log.info("Saved %s", ", ".join(p.name for p in saved) or "nothing")
        return saved

    # -- Voice -------------------------------------------------------------------------------

    def start_voice(self) -> None:
        self.voice.listen()

    def stop_voice(self) -> None:
        self.voice.stop_listening()

    def list_microphones(self) -> None:
        self.voice.list_microphones()

    def install_speech_model(self) -> None:
        self.voice.install_model()

    # -- Server -------------------------------------------------------------------------------

    def start_server(self) -> None:
        self.server.start(self.settings.connection,
                          on_ready=self.connect if self.settings.connection.auto_connect
                          else lambda: None)

    def stop_server(self) -> None:
        if self.worker.busy:
            log.warning("Stop the arm before stopping the server.")
            return

        def stop() -> None:
            if self.worker.connected:
                self.worker.motion_enabled = False
                self.worker.submit("Disconnecting", self.worker.disconnect, motion=False)
                deadline = time.monotonic() + 5.0
                while self.worker.connected and time.monotonic() < deadline:
                    time.sleep(0.05)
            self.server.stop()
        self._helper("server-stop", stop)

    def connect_serial(self, port: str) -> None:
        control = self.worker.control
        if control is None:
            log.warning("Connect to the server first.")
            return

        def link() -> None:
            if control.connect_hardware(port):
                log.info("The server is connecting to the arm on %s.", port)
            else:
                log.warning("The server did not accept serial port %s.", port)
        self._helper("serial-connect", link)

    # -- Keys -----------------------------------------------------------------------------------

    def confirmed(self, key: str, prompt: str) -> bool:
        """True on the second press of ``key`` inside the confirm window."""
        now = time.monotonic()
        if self._confirm_key == key and now < self._confirm_until:
            self._confirm_until = 0.0
            return True
        self._confirm_key, self._confirm_prompt = key, prompt
        self._confirm_until = now + CONFIRM_WINDOW_S
        log.info("%s", prompt)
        return False

    def key_press(self, name: str) -> None:
        """A key went down in the station window (auto-repeat already left out)."""
        if name == "space":
            self.stop()
            return
        # While voice is on, M is its talk key, even mid-workflow, so "end seek"
        # or "stop" can be said at any time; otherwise M drop-calibrates.
        if name == "m" and self.voice.status.listening:
            self.voice.talk(True)
            return
        if self.drop_cal.active:
            self._drop_key(name)
            return
        if name in JOG_KEYS:
            self.held.press(name)
            return
        actions: dict[str, Callable[[], None]] = {
            "x": self.toggle_seek,
            "t": self._press_calibrate,
            "m": self._press_drop_calibrate,
            "1": self.toggle_auto_exposure,
            "2": self.toggle_auto_focus,
            "z": lambda: self.set_setting("vision.show_reach",
                                          not self.settings.vision.show_reach),
            "p": self.print_pose,
            "c": self.save_pose,
            "y": self.save_yellow,
            "[": lambda: self.step_jog("speed", -SPEED_STEP),
            "]": lambda: self.step_jog("speed", SPEED_STEP),
            "-": lambda: self.step_jog("accel", -SPEED_STEP),
            "=": lambda: self.step_jog("accel", SPEED_STEP),
            "f": lambda: self.set_setting("jog.frame", "TRF" if self.settings.jog.frame == "WRF"
                                          else "WRF"),
            "r": lambda: self.set_setting("jog.rx_free", not self.settings.jog.rx_free),
            "h": self.home,
            "g": lambda: self.home(calibrate_joints=True),
            "v": lambda: self.gripper(close=False),
            "b": lambda: self.gripper(close=True),
        }
        action = actions.get(name)
        if action is not None:
            action()

    def key_release(self, name: str) -> None:
        self.held.release(name)
        if name == "m":
            self.voice.talk(False)

    def focus_lost(self) -> None:
        """The window lost the keyboard: no key may stay held."""
        self.held.drop()
        self.voice.talk(False)

    def _drop_key(self, name: str) -> None:
        phase = self.drop_cal.phase
        if phase == Phase.READY and name == "enter":
            self.run_drop_calibration()
        elif phase == Phase.LOWERING and name in ("q", "e", "j", "l", "i", "k", "u", "o"):
            self.held.press(name)
        else:
            command = {"enter": "enter", "s": "skip", "h": "home", "g": "limit_home",
                       "v": "open", "b": "close", "[": "slower", "]": "faster"}.get(name)
            if command in COMMANDS:
                self.drop_command(command)

    def _press_calibrate(self) -> None:
        if self.worker.seeking or self.worker.busy:
            log.warning("Stop the arm before calibrating.")
        elif self.confirmed("t", "PRESS T AGAIN to recalibrate the table"):
            self.calibrate_table()

    def _press_drop_calibrate(self) -> None:
        if self.worker.seeking or self.worker.busy:
            log.warning("Stop the arm before drop calibrating.")
        elif self.vision.calibration is None:
            log.warning("Drop calibrate needs a table calibration first: press T twice.")
        elif self.confirmed("m", "PRESS M AGAIN to drop calibrate (block in the gripper)"):
            self.plan_drop_calibration()
