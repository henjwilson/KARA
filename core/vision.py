"""What the camera sees: markers, the table map, and tracked blocks.

``Vision`` turns each camera frame into the annotated view and the tracked
blocks. It belongs to the station's vision thread; other threads read its
``status`` (replaced whole, never changed in place) and send it requests.
"""

from __future__ import annotations

import csv
import logging
import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field

import cv2
import numpy as np

import core  # noqa: F401  (puts OpenCV/ on the import path)
from core.drop_profiles import DropProfiles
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
    marker_overlay,
)
from util import block_yaw, detect_colored_blocks, mean_yaw
from workspace import Workspace

log = logging.getLogger(__name__)

BORDER_BGR = (255, 160, 0)
# Muted mint, #6ABB94.
REACH_BGR = (148, 187, 106)
# Outline points are drawn in 1/16 px, antialiased.
OUTLINE_SHIFT = 4
# The stroke is about one screen pixel at the preview's usual size.
OUTLINE_FRAME_PX_PER_STROKE = 900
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


def smooth_outline(contour: np.ndarray, sigma: float = 2.0,
                   tolerance_px: float = 0.5) -> np.ndarray:
    """A traced mask boundary with its pixel stairs smoothed for drawing.

    Each point moves at most ``tolerance_px``, within the pixel grid's own
    uncertainty, so the drawn line keeps the mask's exact shape.
    """
    points = contour.reshape(-1, 2).astype(np.float64)
    radius = int(3 * sigma)
    if len(points) <= 2 * radius:
        return points
    offsets = np.arange(-radius, radius + 1)
    weights = np.exp(-0.5 * (offsets / sigma) ** 2)
    weights /= weights.sum()
    padded = np.vstack((points[-radius:], points, points[:radius]))
    smoothed = np.column_stack([np.convolve(padded[:, axis], weights, mode="valid")
                                for axis in (0, 1)])
    shift = smoothed - points
    length = np.linalg.norm(shift, axis=1, keepdims=True)
    return points + shift * np.minimum(1.0, tolerance_px / np.maximum(length, 1e-9))


def top_pixel(block: dict) -> tuple[float, float]:
    """The measured center of a block's top face; the fitted estimate only
    when no top face was segmented."""
    return block.get("raw_top_xy") or block["top_xy"]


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
        self.top_pixels: list[tuple[float, float]] = []
        self.fit_errors: list[float] = []
        self.yaws: list[float] = []
        self.raw_samples: list[dict] = []
        self.raw_crops: list[np.ndarray] = []
        self.result: tuple[float, float, float, float, float, float,
                           list[dict], list[np.ndarray]] | None = None
        self.done = threading.Event()

    def finish(self) -> None:
        if len(self.xy) >= self.wanted:
            x, y = np.median(np.asarray(self.xy), axis=0)
            px, py = np.median(np.asarray(self.top_pixels), axis=0)
            self.result = (float(x), float(y), mean_yaw(self.yaws), float(px), float(py),
                           float(np.median(self.fit_errors)), list(self.raw_samples),
                           list(self.raw_crops))
        self.done.set()


class Vision:
    def __init__(self, settings: VisionSettings, paths: DataPaths,
                 profiles: DropProfiles) -> None:
        self.settings = settings
        self.paths = paths
        self.profiles = profiles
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
        self.show_saved_drop_points = False
        self.saved_drop_points: tuple[tuple[float, float, float], ...] = ()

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
        self.saved_drop_points = self._read_saved_drop_points()
        self.border_extension = border_extension(calibration, self.paths.reach_map)
        self.border = work_border(cv2.convexHull(np.asarray(
            [m["image_xy"] for m in calibration["markers"]], dtype=np.float32
        )), self.border_extension)
        self.reach_mask = load_reach_mask(homography, frame_size, self.paths.reach_map)
        if self.reach_mask is not None:
            contours, _ = cv2.findContours(self.reach_mask, cv2.RETR_LIST,
                                           cv2.CHAIN_APPROX_NONE)
            self.reach_outline = [np.rint(smooth_outline(c) * (1 << OUTLINE_SHIFT))
                                  .astype(np.int32) for c in contours]
        changes.update(calibration_ok=True, reach_ok=self.reach_mask is not None,
                       calibration_message=f"Loaded {self.paths.calibration.name}.")
        profile = self.profiles.active
        try:
            self.correction = load_drop_correction(self.paths.calibration, profile.csv,
                                                   self.settings.drop_pairs or None,
                                                   profile.stored_sets())
        except (CorrectionUnavailable, *DATA_ERRORS) as exc:
            message = f"Profile '{profile.name}': {exc}"
            log.warning("%s", message)
            changes["correction_message"] = message
        else:
            summary = f"Profile '{profile.name}': {self.correction.summary()}"
            log.info("%s", summary)
            changes.update(correction_ok=True, correction_message=summary)
        self._set(**changes)

    def calibration_reset(self) -> None:
        """A new calibration was saved: the old marker positions no longer matter."""
        self.shift_warned = False

    def set_saved_drop_points_visible(self, visible: bool) -> None:
        """Show or hide the active profile's measured drops on the camera view."""
        self.show_saved_drop_points = visible

    def refresh_saved_drop_points(self) -> None:
        """Reload active-profile overlays after a drop has been measured."""
        self.saved_drop_points = self._read_saved_drop_points()

    def to_table(self, pixels: np.ndarray) -> np.ndarray:
        return project(self.calibration["pixel_to_robot_xy"], pixels)

    def to_robot(self, pixel_xy: tuple[float, float], height: float = 0.0) -> tuple[float, float]:
        if self.correction:
            return self.correction.to_robot(pixel_xy, height)
        xyz = self.cube_camera.on_plane(pixel_xy, height + self.cube_camera.side)
        return float(xyz[0]), float(xyz[1])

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
        if self.show_saved_drop_points and self.calibration is not None:
            self._draw_saved_drop_points(view)
        if s.show_reach and self.reach_mask is not None:
            stroke = max(1, round(view.shape[1] / OUTLINE_FRAME_PX_PER_STROKE))
            cv2.polylines(view, self.reach_outline, True, REACH_BGR, stroke, cv2.LINE_AA,
                          OUTLINE_SHIFT)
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
                                      self.border_extension, detections)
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

    def _read_saved_drop_points(self) -> tuple[tuple[float, float, float], ...]:
        """Camera-map XY and gripper heading for paired drops in the active profile."""
        path = self.profiles.active.csv
        if not path.is_file():
            return ()
        try:
            with path.open(newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))
        except (OSError, csv.Error):
            return ()
        drops = []
        for robot, camera in zip(rows, rows[1:], strict=False):
            if (robot.get("source") != "robot" or camera.get("source") != "camera"
                    or robot.get("timestamp") != camera.get("timestamp")
                    or not robot.get("level")):
                continue
            try:
                rpy = [float(robot[k]) for k in ("rx_deg", "ry_deg", "rz_deg")]
                from placement import _heading
                heading = _heading(rpy)
                if camera.get("top_px_x") and camera.get("top_px_y"):
                    px, py = float(camera["top_px_x"]), float(camera["top_px_y"])
                else:
                    px, py = float(camera["x_mm"]), float(camera["y_mm"])
                    px, py = self._legacy_top_pixel(px, py, int(robot.get("level") or 0))
                drops.append((px, py, heading))
            except (KeyError, TypeError, ValueError):
                continue
        return tuple(drops)

    def _draw_saved_drop_points(self, frame: np.ndarray) -> None:
        for x, y, angle in self.saved_drop_points:
            px, py = int(round(x)), int(round(y))
            if not (0 <= px < frame.shape[1] and 0 <= py < frame.shape[0]):
                continue
            cv2.circle(frame, (px, py), 7, (255, 0, 255), 2)
            cv2.putText(frame, f"{angle:.0f} deg", (px + 8, py - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)

    def _legacy_top_pixel(self, x: float, y: float, level: int) -> tuple[float, float]:
        """Approximate historical top pixels for rows that only saved table XY."""
        from cube_pose import CUBE_SIDE_MM
        return tuple(float(v) for v in self.cube_camera.project(
            np.array([x, y, (level + 1) * CUBE_SIDE_MM])))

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
            seen([self.to_robot(top_pixel(b), b.get("height_mm", 0.0))
                  for b in raw if b["color"] in sought and b.get("top_found")])
        target, leftmost = None, float("inf")
        tops, infos = [], []
        for block in self.blocks:
            steady = block["steady_top_xy"]
            height = block.get("height_mm", 0.0)
            x, y = self.to_robot(steady or top_pixel(block), height)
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
                tx, ty = top_pixel(block)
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
                # The table point under the top face's center, as legacy rows
                # recorded it, but from the measured top face itself.
                xy = tuple(float(v) for v in self.cube_camera.on_plane(
                    block["raw_top_xy"], (request.level + 1) * self.cube_camera.side))
                distance = math.dist(xy, request.near_xy)
                if distance <= SEARCH_RADIUS_MM:
                    candidates.append((distance, xy, block))
            if candidates:
                _, xy, block = min(candidates, key=lambda c: c[0])
                yaw = block_yaw(block, lambda pixels: project(homography, pixels))
                request.xy.append(xy)
                raw_center = block["raw_top_xy"]
                request.top_pixels.append(raw_center)
                request.fit_errors.append(float(block.get("fit_error_px", 0.0)))
                request.yaws.append(yaw)
                left, top, right, bottom = (int(v) for v in block["bbox"])
                pad = max(24, int(max(right - left, bottom - top) * 0.75))
                left, top = max(0, left - pad), max(0, top - pad)
                right, bottom = min(frame.shape[1], right + pad), min(frame.shape[0], bottom + pad)
                request.raw_crops.append(frame[top:bottom, left:right].copy())
                request.raw_samples.append({
                    "elapsed_s": round(max(
                        0.0, time.monotonic() - (request.deadline - request.timeout_s)), 3),
                    "top_px": [float(v) for v in raw_center],
                    "raw_top_box_px": np.asarray(block["raw_top_box"], dtype=float).tolist(),
                    "fitted_cube_box_px": np.asarray(block["top_box"], dtype=float).tolist(),
                    "top_outline_px": np.asarray(block["outline"], dtype=float).tolist(),
                    "map_xy_mm": [float(v) for v in xy],
                    "yaw_deg": float(yaw),
                    "fit_error_px": float(block.get("fit_error_px", 0.0)),
                    "confidence": float(block.get("confidence", 0.0)),
                    "level": int(block["level"]),
                    "height_mm": float(block.get("height_mm", 0.0)),
                    "crop_bounds_px": [left, top, right, bottom],
                })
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
