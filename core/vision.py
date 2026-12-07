"""What the camera sees: markers, the table map, and tracked blocks.

``Vision`` turns each camera frame into the annotated view and the tracked
blocks. It belongs to the station's vision thread; other threads read its
``status`` (replaced whole, never changed in place) and send it requests.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field

import cv2
import numpy as np

import core  # noqa: F401  (puts OpenCV/ on the import path)
from core.settings import BLOCK_COLORS, DataPaths, VisionSettings
from cube_pose import CubeCamera
from placement import CorrectionUnavailable, load_drop_correction
from reach_map import MIN_YAW_DEG, border_extension, load_reach_mask, work_border
from table_fit import project
from table_map import (
    MARKER_ROBOT_COORDS_MM,
    BlockTracker,
    CalibrationUnusable,
    aruco_border,
    check_camera_shift,
    detect_markers,
    load_calibration,
    make_aruco_detector,
    map_xy,
    marker_overlay,
)
from util import block_yaw, detect_colored_blocks, mean_yaw
from workspace import Workspace

log = logging.getLogger(__name__)

BORDER_BGR = (255, 160, 0)
REACH_BGR = (60, 255, 60)
DONE_BGR = (128, 128, 128)
NO_TOP_BGR = (0, 140, 255)
HUD_BGR = (0, 255, 255)
# Frames dropped after a measurement is asked for: they can predate it.
MEASURE_SKIP_FRAMES = 5
# How far from the release point (mm) a detection may be to count as the
# block being measured.
SEARCH_RADIUS_MM = 60.0
MARKER_IDS = tuple(sorted(MARKER_ROBOT_COORDS_MM))
REACH_LEGEND = (f"Inside the green outline the gripper reaches the table vertically "
                f"with {MIN_YAW_DEG} deg of yaw.")
DATA_ERRORS = (OSError, ValueError, KeyError, TypeError, np.linalg.LinAlgError)


@dataclass(frozen=True)
class BlockInfo:
    color: str
    x: float
    y: float
    level: int
    yaw: float | None
    steady: bool
    done: bool


@dataclass(frozen=True)
class VisionStatus:
    calibration_ok: bool = False
    calibration_message: str = "Not loaded yet."
    correction_ok: bool = False
    correction_message: str = ""
    reach_ok: bool = False
    markers_seen: tuple[int, ...] = ()
    blocks: tuple[BlockInfo, ...] = ()
    counts: dict[str, int] = field(default_factory=dict)
    ignored: tuple[str, ...] = ()
    towers: tuple[tuple[float, float, int], ...] = ()
    camera_shift_px: float | None = None
    processing_ms: float = 0.0


class Measurement:
    """Drop calibration's request for where the camera sees the released block."""

    def __init__(self, near_xy: tuple[float, float], level: int, samples: int,
                 timeout_s: float) -> None:
        self.near_xy = near_xy
        self.level = level
        self.wanted = samples
        self.timeout_s = timeout_s
        self.skip = MEASURE_SKIP_FRAMES
        self.deadline: float | None = None
        self.xy: list[tuple[float, float]] = []
        self.yaws: list[float] = []
        self.result: tuple[float, float, float] | None = None
        self.done = threading.Event()

    def finish(self) -> None:
        if len(self.xy) >= self.wanted:
            x, y = np.median(np.asarray(self.xy), axis=0)
            self.result = (float(x), float(y), mean_yaw(self.yaws))
        self.done.set()


class Vision:
    def __init__(self, settings: VisionSettings, paths: DataPaths) -> None:
        self.settings = settings
        self.paths = paths
        self.dictionary = settings.dictionary
        self.detector = make_aruco_detector(settings.dictionary)
        self.tracker = self._new_tracker()
        self.frame_size: tuple[int, int] | None = None
        self.calibration: dict | None = None
        self.correction = None
        self.cube_camera: CubeCamera | None = None
        self.border: np.ndarray | None = None
        self.border_extension: np.ndarray | None = None
        self.reach_mask: np.ndarray | None = None
        self.reach_outline: list = []
        self.workspace = Workspace()
        self.shift_warned = False
        self.blocks: list[dict] = []
        self.measurement: Measurement | None = None
        self.status = VisionStatus()

    def _new_tracker(self) -> BlockTracker:
        s = self.settings
        self._tracker_config = (s.confirm_frames, s.max_jump_px, s.yaw_stable_deg,
                                s.yaw_min_agreement)
        return BlockTracker(s.confirm_frames, max_jump_px=s.max_jump_px,
                            yaw_of=lambda block: block_yaw(block, self.to_table),
                            yaw_stable_deg=s.yaw_stable_deg,
                            yaw_min_agreement=s.yaw_min_agreement)

    def apply_settings(self) -> None:
        """Take up changed tracking settings; a new marker dictionary also
        needs the calibration reloaded."""
        s = self.settings
        if (s.confirm_frames, s.max_jump_px, s.yaw_stable_deg,
                s.yaw_min_agreement) != self._tracker_config:
            self.tracker = self._new_tracker()
        if s.dictionary != self.dictionary:
            self.dictionary = s.dictionary
            self.detector = make_aruco_detector(s.dictionary)
            if self.frame_size is not None:
                self.load(self.frame_size)

    # -- Calibration and correction ------------------------------------------------

    def load(self, frame_size: tuple[int, int]) -> None:
        """Load the calibration, reach map and drop correction; without them
        the view and jogging still work, so the table can be recalibrated."""
        self.frame_size = frame_size
        self.calibration = self.correction = self.cube_camera = None
        self.reach_mask = self.border = self.border_extension = None
        self.reach_outline = []
        self.tracker.tracks.clear()
        changes: dict = {"calibration_ok": False, "correction_ok": False, "reach_ok": False,
                         "correction_message": ""}
        try:
            calibration = load_calibration(self.paths.calibration, frame_size,
                                           self.settings.dictionary)
        except (CalibrationUnusable, *DATA_ERRORS) as exc:
            log.warning("%s", exc)
            self._set(calibration_message=str(exc), **changes)
            return
        homography = calibration["pixel_to_robot_xy"]
        self.calibration = calibration
        self.cube_camera = CubeCamera(homography, frame_size)
        self.border_extension = border_extension(calibration, self.paths.reach_map)
        self.border = work_border(cv2.convexHull(np.asarray(
            [m["image_xy"] for m in calibration["markers"]], dtype=np.float32
        )), self.border_extension)
        self.reach_mask = load_reach_mask(homography, frame_size, self.paths.reach_map)
        if self.reach_mask is not None:
            self.reach_outline, _ = cv2.findContours(self.reach_mask, cv2.RETR_LIST,
                                                     cv2.CHAIN_APPROX_SIMPLE)
        changes.update(calibration_ok=True, reach_ok=self.reach_mask is not None,
                       calibration_message=f"Loaded {self.paths.calibration.name}.")
        try:
            self.correction = load_drop_correction(self.paths.calibration, self.paths.coords_csv,
                                                   self.settings.drop_pairs or None)
        except (CorrectionUnavailable, *DATA_ERRORS) as exc:
            log.warning("%s", exc)
            changes["correction_message"] = str(exc)
        else:
            summary = self.correction.summary()
            log.info("%s", summary)
            changes.update(correction_ok=True, correction_message=summary)
        self._set(**changes)

    def calibration_reset(self) -> None:
        """A new calibration was saved: the old marker positions no longer matter."""
        self.shift_warned = False

    def to_table(self, pixels: np.ndarray) -> np.ndarray:
        xy = project(self.calibration["pixel_to_robot_xy"], pixels)
        return self.correction.to_robot_points(xy) if self.correction else xy

    def to_robot(self, pixel_xy: tuple[float, float], height: float = 0.0) -> tuple[float, float]:
        xy = map_xy(pixel_xy, self.calibration["pixel_to_robot_xy"])
        return self.correction.to_robot(xy, height) if self.correction else xy

    # -- Each frame ------------------------------------------------------------------------

    def process(self, frame: np.ndarray, busy: bool, sought: tuple[str, ...],
                done: Callable[[float, float], bool], seen: Callable[[list], None],
                pick_stacked: bool) -> tuple[np.ndarray, tuple | None, list[dict]]:
        """The annotated view, the block seek should pick next (or None) and
        the markers found.

        While the arm is busy it passes through the view, so blocks aren't
        looked for and tracking starts over once it stops.
        """
        started = time.perf_counter()
        s = self.settings
        detections = detect_markers(frame, self.detector)
        view = frame.copy()
        if s.show_reach and self.reach_mask is not None:
            cv2.polylines(view, self.reach_outline, True, REACH_BGR, 2)
        if s.show_markers:
            marker_overlay(view, detections)
        detected = [] if busy else detect_colored_blocks(
            frame, min_area=s.min_area_px, min_fill=s.min_fill, colors=BLOCK_COLORS,
            camera=self.cube_camera)
        target = None
        shift = None
        if self.calibration is not None:
            self.shift_warned = check_camera_shift(detections, self.calibration,
                                                   self.shift_warned)
            shift = self._camera_shift(detections)
            self.border = work_border(aruco_border(detections, self.border),
                                      self.border_extension)
            if s.show_border:
                cv2.polylines(view, [np.rint(self.border).astype(np.int32)], True, BORDER_BGR, 2)
            target = self._track_blocks(detected, view, busy, sought, done, seen, pick_stacked)
        else:
            self.blocks = []
        ignored = [] if busy else self._ignored_blocks(detected, view)
        self._measure(frame, view)
        self._set(markers_seen=tuple(sorted(m["id"] for m in detections)),
                  counts={c: sum(b["color"] == c for b in self.blocks) for c in BLOCK_COLORS},
                  ignored=tuple(ignored), towers=tuple(self.workspace.towers()),
                  camera_shift_px=shift,
                  processing_ms=(time.perf_counter() - started) * 1000.0)
        return view, target, detections

    def _camera_shift(self, detections: list[dict]) -> float | None:
        saved = {m["id"]: np.asarray(m["image_xy"]) for m in self.calibration["markers"]}
        shifts = [float(np.linalg.norm(m["center"] - saved[m["id"]]))
                  for m in detections if m["id"] in saved]
        return max(shifts) if shifts else None

    def inside_border(self, block: dict) -> bool:
        border = np.asarray(self.border, dtype=np.float32).reshape(-1, 1, 2)
        return (cv2.pointPolygonTest(border, block["center_xy"], True)
                >= -self.settings.border_margin_px)

    def _track_blocks(self, detected: list[dict], view: np.ndarray, busy: bool,
                      sought: tuple[str, ...], done: Callable[[float, float], bool],
                      seen: Callable[[list], None], pick_stacked: bool):
        s = self.settings
        if busy:
            self.tracker.tracks.clear()
        raw = [b for b in detected if self.inside_border(b)]
        self.blocks = self.tracker.update(raw)
        if not busy:
            seen([self.to_robot(b["contact_xy"]) for b in raw if b["color"] in sought])
        target, leftmost = None, float("inf")
        tops, infos = [], []
        for block in self.blocks:
            steady = block["steady_contact_xy"]
            height = block.get("height_mm", 0.0)
            x, y = self.to_robot(steady or block["contact_xy"], height)
            is_sought = block["color"] in sought
            finished = is_sought and done(x, y)
            yaw = block["steady_yaw"]
            level = block.get("level", 0)
            if s.show_blocks:
                if block["top_found"]:
                    outline, color, dot = block["top_box"], block["bgr"], (255, 255, 255)
                else:
                    outline, color, dot = block["box"], NO_TOP_BGR, NO_TOP_BGR
                if finished:
                    color = DONE_BGR
                cv2.polylines(view, [np.rint(outline).astype(np.int32)], True, color, 2)
                tx, ty = block["top_xy"]
                cv2.circle(view, (round(tx), round(ty)), 5, dot, -1)
            if not steady:
                text = f"{block['color']} no good fit"
            else:
                angle = "?" if yaw is None else f"{yaw:.0f} deg"
                text = f"{block['color']} {angle}{f' level {level}' if level else ''}"
                tops.append({"x": x, "y": y, "level": level, "yaw": yaw or 0.0,
                             "color": block["color"]})
            if s.show_labels:
                left, top, _, _ = block["bbox"]
                cv2.putText(view, f"{text} X{x:.0f} Y{y:.0f}", (left, max(20, top - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
            infos.append(BlockInfo(block["color"], x, y, level, yaw, bool(steady), finished))
            # Leftmost in the camera first, so seek sweeps the table left to right.
            if (is_sought and steady and block["yaw_ready"] and not finished
                    and (pick_stacked or level == 0) and block["center_xy"][0] < leftmost):
                target, leftmost = (x, y, yaw, height, block["color"]), block["center_xy"][0]
        self.workspace.update(tops)
        self._set(blocks=tuple(infos))
        return target

    def _ignored_blocks(self, detected: list[dict], view: np.ndarray) -> list[str]:
        """Blocks detection sees but tracking won't use, and why."""
        ignored = []
        for block in detected:
            if self.calibration is None:
                reason = "no calibration"
            elif not self.inside_border(block):
                reason = "outside the blue box"
            else:
                continue
            ignored.append(f"{block['color']}: {reason}")
            if self.settings.show_ignored:
                cv2.polylines(view, [np.rint(block["box"]).astype(np.int32)], True, DONE_BGR, 2)
                left, top, _, _ = block["bbox"]
                cv2.putText(view, f"ignored: {reason}", (left, max(20, top - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        return ignored

    # -- Drop calibration's measurement ---------------------------------------------------

    def _measure(self, frame: np.ndarray, view: np.ndarray) -> None:
        """Median robot XY and average angle of the yellow block at the
        measurement's level nearest where it was let go."""
        request = self.measurement
        if request is None or request.done.is_set():
            return
        if request.skip > 0:
            request.skip -= 1
            return
        if request.deadline is None:
            request.deadline = time.monotonic() + request.timeout_s
        if self.calibration is not None:
            homography = self.calibration["pixel_to_robot_xy"]
            candidates = []
            for block in detect_colored_blocks(frame, border=self.border,
                                               border_margin=self.settings.border_margin_px,
                                               camera=self.cube_camera):
                if not block["top_found"] or block["level"] != request.level:
                    continue
                xy = map_xy(block["contact_xy"], homography)
                distance = math.dist(xy, request.near_xy)
                if distance <= SEARCH_RADIUS_MM:
                    candidates.append((distance, xy, block))
            if candidates:
                _, xy, block = min(candidates, key=lambda c: c[0])
                request.xy.append(xy)
                request.yaws.append(block_yaw(block, lambda pixels: project(homography, pixels)))
                cv2.polylines(view, [np.rint(block["top_box"]).astype(np.int32)],
                              True, HUD_BGR, 2)
        if len(request.xy) >= request.wanted or time.monotonic() >= request.deadline:
            request.finish()

    # -- Status ------------------------------------------------------------------------------

    def _set(self, **changes) -> None:
        values = {name: getattr(self.status, name) for name in VisionStatus.__dataclass_fields__}
        values.update(changes)
        self.status = VisionStatus(**values)


def draw_hud(view: np.ndarray, lines: list[str]) -> None:
    for row, text in enumerate(lines):
        scale = 0.8 if row == 0 else 0.6
        origin = (18, 32 + 28 * row)
        cv2.putText(view, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 4)
        cv2.putText(view, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, HUD_BGR, 2)
