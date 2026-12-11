"""The one place that moves the arm.

``RobotWorker`` runs every motion job and the jogging on its own thread, so a
slow camera frame can't stutter a jog and a long move can't freeze the view.
It also runs every IK computation (planning, the reach map), because the
solver is shared and not thread-safe.

STOP goes out from ``StopSender`` on a second client: a client sends one
request at a time, and the worker's may be busy sending a move. Status comes
from ``StatusPoller`` on that second client too. ``ServerControl`` starts and
stops a parol6 server for this app.
"""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np
import parol6.PAROL6_ROBOT as PAROL6_ROBOT
from parol6 import RobotClient
from parol6.utils.errors import MotionError
from pinokin import so3_rpy

import core  # noqa: F401  (puts OpenCV/ on the import path)
from core.jogging import LOOP_HZ, HeldKeys, Jogger
from core.settings import ConnectionSettings, JogSettings
from placement import TOOL, TOOL_VARIANT, GripperError, set_gripper

log = logging.getLogger(__name__)

MOTION_TIMEOUT_S = 30.0
HOME_TIMEOUT_S = 120.0
# The wave: J5, the wrist joint just above the gripper, nods this far each
# way from home, slowly, a few times.
WAVE_JOINT = 4
WAVE_DEG = 20.0
WAVE_COUNT = 2
WAVE_SPEED = 0.3
WAVE_ACCEL = 0.3
# How often a motion wait wakes to check for Stop.
ABORT_POLL_S = 0.05
STATUS_PERIOD_S = 0.25
SLOW_STATUS_PERIOD_S = 1.0
# Status replies missed in a row before the server counts as not responding.
MISSED_REPLIES_LIMIT = 8
SERVER_START_TIMEOUT_S = 60.0


class Aborted(Exception):
    """Stop was pressed while a job ran."""


class Rejected(Exception):
    """The controller refused a command."""


ROBOT_ERRORS = (MotionError, TimeoutError, GripperError, Rejected)


def apply_tool() -> None:
    """Give the local robot model (used for IK) the gripper the server uses."""
    PAROL6_ROBOT.apply_tool(TOOL, TOOL_VARIANT)


def describe_pose(pose: list[float]) -> str:
    return (f"Position WRF (mm):  X={pose[0]:8.2f}   Y={pose[1]:8.2f}   Z={pose[2]:8.2f}   "
            f"Rotation WRF (deg):  Rx={pose[3]:8.2f}  Ry={pose[4]:8.2f}  Rz={pose[5]:8.2f}")


def pose_from_matrix(matrix) -> list[float] | None:
    """[x, y, z, rx, ry, rz] (mm, deg) from the row-major 4x4 TCP matrix a
    status reply carries, converted as parol6's own pose() does."""
    if matrix is None or len(matrix) != 16:
        return None
    m = np.asarray(matrix, dtype=np.float64).reshape(4, 4)
    rpy = np.zeros(3)
    so3_rpy(np.ascontiguousarray(m[:3, :3]), rpy)
    return [float(m[0, 3]), float(m[1, 3]), float(m[2, 3]), *np.degrees(rpy).tolist()]


def server_reachable(host: str, port: int, timeout: float = 0.5) -> bool:
    from parol6.robot import _is_server_running
    return _is_server_running(host=host, port=port, timeout=timeout)


@dataclass
class _Job:
    name: str
    run: Callable[[], None]
    motion: bool


class RobotWorker(threading.Thread):
    """Runs one job at a time; between jobs, streams the held jog key."""

    def __init__(self, jog: JogSettings, held: HeldKeys) -> None:
        super().__init__(name="robot-worker", daemon=True)
        self.jog_settings = jog
        self.held = held
        self.rbt: RobotClient | None = None
        self.control: RobotClient | None = None
        self.jogger: Jogger | None = None
        self.closing = threading.Event()
        # Motion stays locked until the user enables it.
        self.motion_enabled = False
        # Seeking locks out jogging, and a failed job ends it.
        self.seeking = False
        self.stop_requested: Callable[[], None] = lambda: None
        self._abort = threading.Event()
        self._lock = threading.Lock()
        self._job: _Job | None = None
        self._running: _Job | None = None

    @property
    def connected(self) -> bool:
        return self.rbt is not None

    @property
    def busy(self) -> bool:
        with self._lock:
            return self._running is not None or self._job is not None

    @property
    def job_name(self) -> str:
        with self._lock:
            job = self._running or self._job
            return job.name if job else ""

    @property
    def stopping(self) -> bool:
        return self._abort.is_set() and self.busy

    def submit(self, name: str, run: Callable[[], None], motion: bool = True) -> bool:
        """Queue a job; False, with the reason logged, if it can't run now.

        A motion job needs a connection and motion enabled.
        """
        if motion and self.rbt is None:
            log.warning("%s: not connected to the robot (see Connection).", name)
            return False
        if motion and not self.motion_enabled:
            log.warning("%s: motion is locked. Enable motion first (footer or Connection).", name)
            return False
        with self._lock:
            if self._running is not None or self._job is not None:
                busy = (self._running or self._job).name
                log.warning("%s: the arm is busy (%s); stop it first (Space).", name, busy)
                return False
            self._abort.clear()
            self._job = _Job(name, run, motion)
            return True

    def stop_motion(self) -> None:
        """Abandon the queued job, abort the running one and send STOP."""
        with self._lock:
            self._job = None
        self._abort.set()
        self.held.drop()
        self.stop_requested()

    def cancel(self) -> None:
        """Abort the running job without sending STOP, for jobs that don't move."""
        with self._lock:
            self._job = None
        self._abort.set()

    def _take_job(self) -> _Job | None:
        with self._lock:
            job, self._job = self._job, None
            self._running = job
            return job

    def run(self) -> None:
        while not self.closing.is_set():
            job = self._take_job()
            try:
                if job is not None:
                    if self.jogger is not None:
                        self.jogger.halt()
                    job.run()
                elif self.jogger is not None:
                    jog = self.motion_enabled and not self.seeking
                    self.jogger.update(self.held.active() if jog else None)
            except Aborted:
                log.info("Stopped. The arm is holding where it is.")
            except ROBOT_ERRORS as exc:
                log.error("Robot error: %s", exc)
                self.seeking = False
                if self.jogger is not None:
                    self.jogger.restart()
            except Exception:
                if self.closing.is_set():
                    break
                log.exception("Unexpected error in %s", job.name if job else "jogging")
                self.seeking = False
                if self.jogger is not None:
                    self.jogger.restart()
            finally:
                with self._lock:
                    self._running = None
            if job is None:
                time.sleep(1.0 / LOOP_HZ)

    # -- Used by jobs, on this thread --------------------------------------

    def check_abort(self) -> None:
        if self._abort.is_set():
            raise Aborted

    def pause(self, seconds: float) -> None:
        """Wait, or raise Aborted as soon as Stop is pressed."""
        if self._abort.wait(seconds):
            raise Aborted

    @property
    def aborting(self) -> bool:
        return self._abort.is_set()

    def run_motion(self, send: Callable[[], int], timeout: float = MOTION_TIMEOUT_S) -> None:
        """Send a motion and wait for it, or raise once Stop is pressed.

        ``send`` must queue the move without waiting for it (``wait=False``):
        a move's own wait can't see Stop, and a stopped move never completes,
        so it would hold the job for its whole timeout and then let the caller
        go on to its next step. A stopped command can also read as completed,
        so Stop is checked whichever way the wait ends.
        """
        self.check_abort()
        index = send()
        if index < 0:
            raise Rejected(f"controller rejected the command (result {index})")
        deadline = time.monotonic() + timeout
        while True:
            finished = self.rbt.wait_command(index, timeout=ABORT_POLL_S)
            self.check_abort()
            if finished:
                return
            if time.monotonic() >= deadline:
                raise TimeoutError(f"motion timed out after {timeout:.0f} s")

    def gripper(self, close: bool) -> None:
        self.check_abort()
        set_gripper(self.rbt, close=close)
        log.info("Gripper %s.", "closed" if close else "open")

    def home(self, calibrate_joints: bool = False) -> None:
        log.info("Calibrated homing: each joint seeks its limit switch..."
                 if calibrate_joints else "Homing...")
        self.run_motion(lambda: self.rbt.home(calibrate=calibrate_joints), HOME_TIMEOUT_S)
        log.info("Home complete.")

    def wave(self) -> None:
        """Home, then nod the wrist up and down: home keeps the gripper clear
        of the table whatever the arm was doing before."""
        self.home()
        start = self.rbt.angles()
        if not start or not any(start):
            raise Rejected("no joint angles to wave from")
        log.info("Waving...")
        for _ in range(WAVE_COUNT):
            for offset in (WAVE_DEG, -WAVE_DEG):
                angles = list(start)
                angles[WAVE_JOINT] += offset
                self.run_motion(lambda a=angles: self.rbt.move_j(
                    a, speed=WAVE_SPEED, accel=WAVE_ACCEL, wait=False))
        self.run_motion(lambda: self.rbt.move_j(list(start), speed=WAVE_SPEED,
                                                accel=WAVE_ACCEL, wait=False))
        log.info("Wave done.")

    # -- Connection, as jobs on this thread ---------------------------------

    def connect(self, host: str, port: int) -> None:
        if self.rbt is not None:
            return
        if not server_reachable(host, port):
            log.warning("No parol6 server answers at %s:%s. Start one under Connection.",
                        host, port)
            return
        rbt = RobotClient(host=host, port=port)
        control = RobotClient(host=host, port=port)
        try:
            tool_index = rbt.select_tool(TOOL, TOOL_VARIANT)
            if tool_index >= 0:
                rbt.wait_command(tool_index)
        except BaseException as exc:
            rbt.close()
            control.close()
            if isinstance(exc, ROBOT_ERRORS):
                log.error("Could not set up the gripper tool: %s", exc)
                return
            raise
        self.rbt, self.control = rbt, control
        self.jogger = Jogger(rbt, self.jog_settings)
        log.info("Connected to the parol6 server at %s:%s.", host, port)

    def disconnect(self) -> None:
        rbt, control = self.rbt, self.control
        self.jogger = None
        self.rbt = self.control = None
        for client in (rbt, control):
            if client is not None:
                client.close()
        if rbt is not None:
            log.info("Disconnected from the robot.")


class StopSender(threading.Thread):
    """Sends STOP when asked, and repeats it until the running job has ended.

    Sending a move blocks until the server answers, so a job can't see Stop
    while sending. Repeating STOP catches a move that went out just after the
    first, which nothing else could cancel.
    """

    def __init__(self, worker: RobotWorker) -> None:
        super().__init__(name="robot-stop", daemon=True)
        self.worker = worker
        self.closing = threading.Event()
        self._wanted = threading.Event()
        worker.stop_requested = self.request

    def request(self) -> None:
        self._wanted.set()

    def run(self) -> None:
        while not self.closing.is_set():
            if not self._wanted.wait(timeout=0.2):
                continue
            self._wanted.clear()
            self._send()
            while self.worker.stopping and not self.closing.is_set():
                if self._wanted.wait(timeout=1.0 / LOOP_HZ):
                    self._wanted.clear()
                self._send()

    def _send(self) -> None:
        control = self.worker.control
        if control is None:
            return
        try:
            if not control.stop():
                log.warning("The controller did not acknowledge STOP.")
        except (MotionError, TimeoutError, RuntimeError, OSError) as exc:
            log.error("STOP could not be sent: %s", exc)


@dataclass(frozen=True)
class RobotStatus:
    server_reachable: bool = False
    connected: bool = False
    responding: bool = False
    hardware_connected: bool | None = None
    simulator: bool | None = None
    pose: list[float] | None = None
    angles: list[float] | None = None
    estop_pressed: bool | None = None
    activity: str = ""
    command: str = ""
    error: str = ""
    updated: float = field(default_factory=time.monotonic)


class StatusPoller(threading.Thread):
    """Reads the robot's status a few times a second."""

    def __init__(self, worker: RobotWorker, connection: ConnectionSettings) -> None:
        super().__init__(name="robot-status", daemon=True)
        self.worker = worker
        self.connection = connection
        self.closing = threading.Event()
        self.status = RobotStatus()
        self._missed = 0
        self._slow_due = 0.0
        self._slow: dict = {}

    def run(self) -> None:
        while not self.closing.wait(STATUS_PERIOD_S):
            try:
                self.status = self._poll()
            except (MotionError, TimeoutError, RuntimeError, OSError) as exc:
                log.debug("Status poll failed: %s", exc)
                self.status = RobotStatus(server_reachable=False,
                                          connected=self.worker.connected)

    def _poll(self) -> RobotStatus:
        control = self.worker.control
        if control is None:
            self._missed, self._slow = 0, {}
            now = time.monotonic()
            if now < self._slow_due:
                return RobotStatus(server_reachable=self.status.server_reachable)
            self._slow_due = now + SLOW_STATUS_PERIOD_S
            return RobotStatus(server_reachable=server_reachable(
                self.connection.host, self.connection.port))
        status = control.status()
        self._missed = 0 if status is not None else self._missed + 1
        now = time.monotonic()
        if now >= self._slow_due:
            self._slow_due = now + SLOW_STATUS_PERIOD_S
            ping = control.ping()
            activity = control.activity()
            self._slow = {
                "hardware_connected": None if ping is None else ping.hardware_connected,
                "simulator": control.is_simulator() if ping is not None else None,
                "activity": "" if activity is None else getattr(
                    activity.state, "name", str(activity.state)),
                "command": "" if activity is None else activity.command,
                "error": "" if activity is None else activity.error,
            }
        if status is None:
            return RobotStatus(server_reachable=self._missed < MISSED_REPLIES_LIMIT,
                               connected=True, responding=False,
                               pose=self.status.pose, angles=self.status.angles, **self._slow)
        io = list(status.io)
        return RobotStatus(server_reachable=True, connected=True, responding=True,
                           pose=pose_from_matrix(status.pose), angles=list(status.angles),
                           estop_pressed=bool(io[4] == 0) if len(io) > 4 else None,
                           **self._slow)


class ServerControl:
    """A parol6 server started by this app, if any."""

    def __init__(self) -> None:
        self._robot = None
        self._lock = threading.Lock()
        self.state = "stopped"

    @property
    def running(self) -> bool:
        return self._robot is not None

    def start(self, connection: ConnectionSettings, on_ready: Callable[[], None]) -> None:
        """Start the server on a background thread, then call ``on_ready``."""
        with self._lock:
            if self.state == "starting" or self.running:
                log.info("The parol6 server is already %s.", self.state)
                return
            self.state = "starting"
        threading.Thread(target=self._start, args=(connection, on_ready),
                         name="server-start", daemon=True).start()

    def _start(self, connection: ConnectionSettings, on_ready: Callable[[], None]) -> None:
        host, port = connection.host, connection.port
        if server_reachable(host, port):
            log.info("A parol6 server is already running at %s:%s.", host, port)
            self.state = "external"
            on_ready()
            return
        from parol6.robot import Robot

        extra_env = {"PAROL6_FAKE_SERIAL": "1"} if connection.simulator else None
        serial = connection.serial_port or None
        where = "simulator" if connection.simulator else (serial or "the configured serial port")
        log.info("Starting the parol6 server at %s:%s (%s)...", host, port, where)
        try:
            robot = Robot(host=host, port=port, timeout=SERVER_START_TIMEOUT_S,
                          normalize_logs=True)
            robot.start(com_port=serial, extra_env=extra_env)
        except (RuntimeError, OSError) as exc:
            log.error("The parol6 server did not start: %s", exc)
            self.state = "failed"
            return
        self._robot = robot
        self.state = "running"
        log.info("The parol6 server is running.")
        on_ready()

    def stop(self) -> None:
        robot = self._robot
        if robot is None:
            if self.state == "external":
                log.info("That server was not started here; stop it where it runs.")
            return
        self._robot = None
        robot.stop()
        self.state = "stopped"
        log.info("The parol6 server has stopped.")
