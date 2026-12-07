"""The one owner of the camera.

``CameraSession`` reads frames on its own thread and keeps only the latest,
so a slow consumer never works through a backlog of stale frames. Exposure
and focus are set over USB on the same thread, between frames, so the GUI
never waits on the camera. A lost camera is reopened every few seconds.
"""

from __future__ import annotations

import logging
import platform
import queue
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

import cv2
import numpy as np

import core  # noqa: F401  (puts OpenCV/ on the import path)

log = logging.getLogger(__name__)

# A camera just released by another program can take a moment to deliver.
FIRST_FRAME_ATTEMPTS = 30
# Failed reads in a row before the camera counts as lost.
LOST_AFTER_FAILURES = 15
REOPEN_EVERY_S = 3.0


def open_capture(device: int, width: int, height: int):
    """Open camera ``device`` at the requested size."""
    backend = cv2.CAP_DSHOW if platform.system() == "Windows" else cv2.CAP_ANY
    capture = cv2.VideoCapture(device, backend)
    if capture.isOpened():
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    return capture


@dataclass(frozen=True)
class CameraStatus:
    state: str = "stopped"  # stopped, opening, running, lost, failed
    device: int = 0
    frame_size: tuple[int, int] | None = None
    fps: float = 0.0
    message: str = ""
    controls: bool = False
    controls_message: str = ""
    auto_exposure: bool = True
    exposure: int = 0
    exposure_range: tuple[int, int] = (0, 0)
    auto_focus: bool = True
    focus: int = 0
    focus_range: tuple[int, int] = (0, 0)


class CameraSession:
    def __init__(self, open_capture: Callable = open_capture,
                 use_controls: bool = True) -> None:
        self._open_capture = open_capture
        self._use_controls = use_controls
        self.status = CameraStatus(controls_message="" if use_controls else
                                   "Exposure and focus controls are off.")
        self._thread: threading.Thread | None = None
        self._halt = threading.Event()
        self._frame_ready = threading.Condition()
        self._frame: np.ndarray | None = None
        self._frame_id = 0
        self._requests: queue.SimpleQueue[Callable[[], None]] = queue.SimpleQueue()
        self._controls = None
        self._controls_tried = False

    # -- Lifecycle ------------------------------------------------------------

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self, device: int, width: int, height: int) -> None:
        if self.running:
            return
        self._halt.clear()
        self.status = CameraStatus(state="opening", device=device,
                                   controls=self._controls is not None,
                                   controls_message=self.status.controls_message)
        self._thread = threading.Thread(target=self._run, args=(device, width, height),
                                        name="camera", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        thread = self._thread
        if thread is None:
            return
        self._halt.set()
        thread.join(timeout=5.0)
        if thread.is_alive():
            log.warning("The camera did not close within 5 s.")
        self._thread = None
        self._set(state="stopped", fps=0.0, message="")
        with self._frame_ready:
            self._frame_ready.notify_all()

    def close(self) -> None:
        self.stop()
        if self._controls is not None:
            self._controls.close()
            self._controls = None

    # -- Frames -----------------------------------------------------------------

    def latest(self) -> tuple[int, np.ndarray | None]:
        with self._frame_ready:
            return self._frame_id, self._frame

    def wait_frame(self, after_id: int, timeout: float) -> tuple[int, np.ndarray | None]:
        """The first frame newer than ``after_id``, or the latest on timeout."""
        with self._frame_ready:
            self._frame_ready.wait_for(lambda: self._frame_id != after_id, timeout=timeout)
            return self._frame_id, self._frame

    def _run(self, device: int, width: int, height: int) -> None:
        while not self._halt.is_set():
            capture = self._open(device, width, height)
            if capture is None:
                if self._halt.wait(REOPEN_EVERY_S):
                    break
                continue
            try:
                self._stream(capture)
            finally:
                capture.release()
            if not self._halt.is_set():
                self._set(state="lost", fps=0.0,
                          message=f"Camera {device} stopped delivering frames; reopening...")
                log.warning("Camera %s stopped delivering frames; reopening.", device)
                if self._halt.wait(REOPEN_EVERY_S):
                    break

    def _open(self, device: int, width: int, height: int):
        self._set(state="opening", message=f"Opening camera {device}...")
        try:
            capture = self._open_capture(device, width, height)
        except cv2.error as exc:
            self._set(state="failed", message=f"Could not open camera {device}: {exc}")
            return None
        if capture is None or not capture.isOpened():
            self._set(state="failed", message=f"Could not open camera {device}.")
            return None
        for _ in range(FIRST_FRAME_ATTEMPTS):
            ok, frame = capture.read()
            if ok and frame is not None:
                self._publish(frame)
                size = (int(frame.shape[1]), int(frame.shape[0]))
                if size != (width, height):
                    log.warning("Camera %s gives %dx%d frames, not the %dx%d asked for.",
                                device, size[0], size[1], width, height)
                self._set(state="running", frame_size=size, message="")
                log.info("Camera %s running at %dx%d.", device, *size)
                self._open_controls()
                return capture
            if self._halt.wait(0.1):
                break
        capture.release()
        self._set(state="failed", message=f"Camera {device} opened but gave no frame.")
        return None

    def _stream(self, capture) -> None:
        failures = 0
        count, since = 0, time.monotonic()
        while not self._halt.is_set():
            self._run_requests()
            ok, frame = capture.read()
            if not ok or frame is None:
                failures += 1
                if failures >= LOST_AFTER_FAILURES:
                    return
                time.sleep(0.02)
                continue
            failures = 0
            self._publish(frame)
            count += 1
            elapsed = time.monotonic() - since
            if elapsed >= 1.0:
                self._set(fps=count / elapsed)
                count, since = 0, time.monotonic()

    def _publish(self, frame: np.ndarray) -> None:
        with self._frame_ready:
            self._frame = frame
            self._frame_id += 1
            self._frame_ready.notify_all()

    def _set(self, **changes) -> None:
        values = {name: getattr(self.status, name) for name in CameraStatus.__dataclass_fields__}
        values.update(changes)
        self.status = CameraStatus(**values)

    # -- Exposure and focus -------------------------------------------------------

    def _open_controls(self) -> None:
        if self._controls is not None or self._controls_tried or not self._use_controls:
            if self._controls is not None:
                self._read_controls()
            return
        self._controls_tried = True
        try:
            from camera_controls import open_controls
        except ImportError as exc:
            self._set(controls=False, controls_message=str(exc))
            log.warning("%s", exc)
            return
        controls, reason = open_controls()
        if controls is None:
            self._set(controls=False, controls_message=reason)
            log.warning("%s", reason)
            return
        self._controls = controls
        self._read_controls()

    def _read_controls(self) -> None:
        controls = self._controls
        try:
            self._set(controls=True, controls_message="",
                      auto_exposure=controls.auto_exposure, exposure=controls.exposure,
                      exposure_range=tuple(controls.exposure_range),
                      auto_focus=controls.auto_focus, focus=controls.focus,
                      focus_range=tuple(controls.focus_range))
        except OSError as exc:
            self._lose_controls(exc)

    def _lose_controls(self, exc: Exception) -> None:
        log.warning("Camera controls stopped responding: %s", exc)
        self._controls = None
        self._set(controls=False, controls_message=f"Camera controls stopped responding: {exc}")

    def _run_requests(self) -> None:
        while True:
            try:
                request = self._requests.get_nowait()
            except queue.Empty:
                return
            if self._controls is None:
                log.warning("Exposure and focus controls are unavailable: %s",
                            self.status.controls_message or "camera not running")
                continue
            try:
                request()
            except OSError as exc:
                # pyusb's USBError is an OSError too.
                self._lose_controls(exc)
                continue
            self._read_controls()

    def set_auto_exposure(self, auto: bool) -> None:
        """Auto exposure on, or off at the value auto chose, so the picture
        doesn't jump."""
        def apply() -> None:
            if auto:
                self._controls.set_auto_exposure()
            else:
                self._controls.set_exposure(self._controls.exposure)
        self._requests.put(apply)

    def set_exposure(self, value: int) -> None:
        self._requests.put(lambda: self._controls.set_exposure(int(value)))

    def set_auto_focus(self, auto: bool) -> None:
        def apply() -> None:
            if auto:
                self._controls.set_auto_focus()
            else:
                self._controls.set_focus(self._controls.focus)
        self._requests.put(apply)

    def set_focus(self, value: int) -> None:
        def apply() -> None:
            from camera_controls import FOCUS_STEP
            self._controls.set_focus(FOCUS_STEP * round(int(value) / FOCUS_STEP))
        self._requests.put(apply)
