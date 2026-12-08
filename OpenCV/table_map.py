"""Map ArUco markers and colored blocks from camera pixels into robot WRF XY.

Calibrating fits the pixel -> robot table map from the four markers and saves
it to table_calibration.json; tracking keeps a block only once it has been
seen steadily over several frames.
"""

from __future__ import annotations

import csv
import json
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

from drop_pairs import archive_pairs, carried_pairs
from table_fit import PAIRING_MARGIN, fit_similarity, fit_table, is_mirrored, project
from cube_pose import CUBE_SIDE_MM
from util import robust_yaw


DEFAULT_CALIBRATION = Path(__file__).with_name("table_calibration.json")


def _write_calibration(path: Path, data: dict) -> None:
    """Replace the calibration only after its complete JSON is on disk."""
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)
COORDS_CSV = Path(__file__).resolve().parent.parent / "programs" / "cartesian_coords.csv"
# A camera row and a robot row this close (mm) are the same block.
REFINE_PAIR_MM = 40.0
REFINE_MIN_PAIRS = 3
DICTIONARIES = ("4X4_50", "4X4_100", "5X5_100", "6X6_250", "7X7_1000")
CALIBRATION_FRAMES = 15
# Before a block is picked its angle must hold within this (deg), over at least
# this share of the frames.
YAW_STABLE_DEG = 2.5
YAW_MIN_AGREEMENT = 0.6
# Warn when a calibration marker has moved this far in the image.
CAMERA_SHIFT_WARN_PX = 15.0

# Robot WRF millimeters of each marker's center, touched with the
# PNEUMATIC/vertical gripper's TCP held just above the marker. Seen from the
# camera: ID 5 top-left, 8 top-right, 2 bottom-right, 11 bottom-left (so
# image-right is robot +Y and image-down is robot +X, with the base at the
# top center).
MARKER_ROBOT_COORDS_MM = {
    2: (278.16, 294.59, 9.22),
    5: (144.35, -284.59, -5.13),
    8: (127.36, 290.78, -4.22),
    11: (299.92, -280.90, 8.87),
}
# How far above the table surface the TCP was when touching the markers; the
# fitted table plane is this much below the touched points.
TOUCH_GAP_MM = 2.0


class CalibrationUnusable(Exception):
    """The saved table calibration can't be used as things are; the message
    says what to do about it."""


def make_aruco_detector(dictionary_name: str):
    aruco = getattr(cv2, "aruco", None)
    if aruco is None:
        raise ImportError(
            "cv2.aruco is missing. Install the requirements with: "
            "python -m pip install -r requirements-kara-gui.txt"
        )
    dictionary = aruco.getPredefinedDictionary(
        getattr(aruco, f"DICT_{dictionary_name}")
    )
    if hasattr(aruco, "ArucoDetector"):
        return aruco.ArucoDetector(dictionary)
    parameters = (
        aruco.DetectorParameters()
        if hasattr(aruco, "DetectorParameters")
        else aruco.DetectorParameters_create()
    )
    return dictionary, parameters


def detect_markers(frame: np.ndarray, detector) -> list[dict]:
    if hasattr(detector, "detectMarkers"):
        corners, ids, _rejected = detector.detectMarkers(frame)
    else:
        dictionary, parameters = detector
        corners, ids, _rejected = cv2.aruco.detectMarkers(
            frame, dictionary, parameters=parameters
        )
    if ids is None:
        return []
    detections = []
    for marker_id, corner_set in zip(ids.flatten().tolist(), corners):
        points = np.asarray(corner_set, dtype=np.float32).reshape(4, 2)
        center = points.mean(axis=0)
        detections.append({"id": int(marker_id), "corners": points, "center": center})
    return detections


def marker_overlay(frame: np.ndarray, detections: list[dict]) -> None:
    for marker in detections:
        pts = np.rint(marker["corners"]).astype(np.int32)
        cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
        cx, cy = np.rint(marker["center"]).astype(int)
        cv2.circle(frame, (cx, cy), 4, (0, 0, 255), -1)
        cv2.putText(
            frame, f"ID {marker['id']}", (cx + 8, cy - 8),
            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (30, 255, 30), 2,
        )


def calibrate(
    frame_size: tuple[int, int],
    corners_by_id: dict[int, np.ndarray],
    path: Path,
    dictionary_name: str,
    marker_size_mm: float | None = None,
    coords_csv: Path = COORDS_CSV,
) -> None:
    missing = sorted(set(MARKER_ROBOT_COORDS_MM) - set(corners_by_id))
    if missing:
        raise ValueError(
            f"Could not see calibrated marker ID(s) {missing}. Put all four "
            "calibrated markers in view, then calibrate again."
        )
    ids = sorted(MARKER_ROBOT_COORDS_MM)
    corners = np.asarray([corners_by_id[i] for i in ids], dtype=np.float64)
    robot = np.asarray([MARKER_ROBOT_COORDS_MM[i] for i in ids], dtype=np.float64)
    centers_px = corners.mean(axis=1)
    if cv2.contourArea(cv2.convexHull(centers_px.astype(np.float32))) < 100:
        raise ValueError("Calibration markers are too close together in the image.")
    if cv2.contourArea(cv2.convexHull(robot[:, :2].astype(np.float32))) < 100:
        raise ValueError("Robot marker coordinates are too close/collinear.")

    print("Fitting table geometry (checking all marker pairings)...")
    given, best = fit_table(corners, robot[:, :2], marker_size_mm)
    fit = given
    if best.pairing != given.pairing and best.cost * PAIRING_MARGIN < given.cost:
        fit = best
        robot = robot[list(best.pairing)]
        print("WARNING: the preset marker coordinates look mixed up. They fit the "
              "camera geometry much better paired like this:")
        for marker_id, source in zip(ids, best.pairing):
            if ids[source] != marker_id:
                print(f"  ID {marker_id} <- coordinates listed for ID {ids[source]}")
        print("Using the corrected pairing. Fix MARKER_ROBOT_COORDS_MM in "
              "OpenCV/table_map.py to match.")
    elif best.pairing != given.pairing:
        # The touched points are too symmetric for the camera to tell these
        # pairings apart, so the configured one is kept.
        print("NOTE: the camera can't confirm the marker pairing; this one fits "
              "almost as well:")
        for marker_id, source in zip(ids, best.pairing):
            if ids[source] != marker_id:
                print(f"  ID {marker_id} <- coordinates listed for ID {ids[source]}")
        print("If the robot goes to the wrong spot, swap MARKER_ROBOT_COORDS_MM "
              "in OpenCV/table_map.py to that pairing.")

    homography = fit.homography
    denominators = centers_px @ homography[2, :2] + homography[2, 2]
    if float(denominators.min()) * float(denominators.max()) <= 0:
        raise ValueError("Calibration folds the camera view; check the markers lie flat.")
    if is_mirrored(homography, centers_px.mean(axis=0)):
        raise ValueError("Calibration came out mirrored; check marker coordinates.")

    heights = robot[:, 2] - TOUCH_GAP_MM
    z_design = np.column_stack((robot[:, 0], robot[:, 1], np.ones(len(robot))))
    z_plane, *_ = np.linalg.lstsq(z_design, heights, rcond=None)
    z_rms_mm = float(np.sqrt(np.mean((heights - z_design @ z_plane) ** 2)))
    touch_rms_mm = float(np.sqrt(np.mean(fit.touch_residuals_mm ** 2)))

    marker_records = []
    for index, marker_id in enumerate(ids):
        values = robot[index]
        print(f"ArUco ID {marker_id}: robot X={values[0]:.1f} Y={values[1]:.1f} "
              f"Z={values[2]:.1f} mm | camera puts it "
              f"{fit.touch_residuals_mm[index]:.1f} mm from there")
        marker_records.append({
            "id": marker_id,
            "image_xy": centers_px[index].tolist(),
            "image_corners": corners[index].tolist(),
            "robot_xyz_mm": values.tolist(),
            "fitted_xy_mm": fit.centers_mm[index].tolist(),
        })

    drop_sets = []
    if path.is_file():
        previous = json.loads(path.read_text(encoding="utf-8"))
        if previous.get("version") == 3:
            drop_sets = archive_pairs(previous, coords_csv)
    calibration = {
        "version": 3,
        "created_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "image_size": list(frame_size),
        "dictionary": dictionary_name,
        "pixel_to_robot_xy": homography.tolist(),
        "table_z_mm": float(np.mean(heights)),
        "table_z_plane": z_plane.tolist(),
        "table_z_rms_mm": z_rms_mm,
        "markers": marker_records,
        "marker_size_mm": fit.marker_size_mm,
        "touch_rms_mm": touch_rms_mm,
        "corner_rms_mm": fit.corner_rms_mm,
        "drop_sets": drop_sets,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    _write_calibration(path, calibration)
    size_note = "given" if marker_size_mm else "measured — compare with a ruler"
    print(f"Saved calibration to {path}")
    print(f"Marker size: {fit.marker_size_mm:.1f} mm ({size_note})")
    print(f"Touched points vs camera geometry: {touch_rms_mm:.1f} mm RMS")
    print(f"Marker squareness error: {fit.corner_rms_mm:.2f} mm RMS")
    print(f"Table-height plane residual: {z_rms_mm:.2f} mm RMS")
    if touch_rms_mm > 10:
        print("WARNING: the touched robot coordinates disagree with the camera by "
              "more than 10 mm. Re-touch the marker centers (check the tool/TCP "
              "is set correctly) for better accuracy.")
    if fit.corner_rms_mm > 2:
        print("WARNING: the markers don't look like flat, equal squares. Make sure "
              "they lie flat and are all printed at the same size.")
    if drop_sets:
        kept = len(carried_pairs(calibration)[0])
        stored = sum(len(s["pairs"]) for s in drop_sets)
        print(f"Drop-calibrate pairs: {kept} of {stored} carried into this calibration.")
    print("Keep the camera fixed and use this same camera resolution for tracking.")


def load_calibration(
    path: Path, frame_size: tuple[int, int], dictionary_name: str
) -> dict:
    if not path.is_file():
        raise CalibrationUnusable(
            f"No table calibration at {path}. Calibrate the table first "
            "(Calibrate, or press T twice)."
        )
    data = json.loads(path.read_text(encoding="utf-8"))
    saved = sorted(tuple(np.round(m["robot_xyz_mm"], 2)) for m in data.get("markers", []))
    expected = sorted(tuple(np.round(v, 2)) for v in MARKER_ROBOT_COORDS_MM.values())
    if data.get("version") != 3 or saved != expected:
        raise CalibrationUnusable(
            "This calibration is from an older calibration method or marker "
            "coordinates. Recalibrate the table (Calibrate, or press T twice)."
        )
    saved_size = tuple(int(value) for value in data["image_size"])
    if saved_size != frame_size:
        raise CalibrationUnusable(
            f"Camera frame is {frame_size[0]}x{frame_size[1]}, but calibration was "
            f"made at {saved_size[0]}x{saved_size[1]}. Recalibrate at this resolution "
            f"or set the camera back to {saved_size[0]}x{saved_size[1]}."
        )
    if data.get("dictionary") != dictionary_name:
        raise CalibrationUnusable(
            f"Calibration uses DICT_{data.get('dictionary')}; set the marker "
            f"dictionary to {data.get('dictionary')} or recalibrate."
        )
    data["pixel_to_robot_xy"] = np.asarray(
        data["pixel_to_robot_xy"], dtype=np.float64
    )
    return data


def refine_calibration(path: Path, coords_csv: Path = COORDS_CSV) -> None:
    """Correct the pixel -> robot map with block positions measured both ways.

    Pairs each ``camera`` row saved since the map last changed with the
    nearest ``robot`` row (the TCP touched to that block), then fits a
    rotation + scale + shift taking camera XY onto robot XY. Few pairs can't
    support a freer correction without overfitting.
    """
    data = json.loads(path.read_text(encoding="utf-8"))
    since = datetime.fromisoformat(data.get("updated_utc", data["created_utc"]))
    with coords_csv.open(newline="", encoding="utf-8") as coords_file:
        rows = [r for r in csv.DictReader(coords_file) if r.get("timestamp")]
    # Rows from before the map last changed belong to pairs already used, so
    # an old robot row must not be paired with a new camera row.
    recent = [r for r in rows if datetime.fromisoformat(r["timestamp"]) >= since]
    robot = [r for r in recent if r.get("source") == "robot"]
    camera = [r for r in recent if r.get("source") == "camera"]
    skipped = len(rows) - len(recent)
    if skipped:
        print(f"Ignoring {skipped} row(s) taken before the calibration "
              "last changed (they used an older map).")

    def xy(row: dict) -> np.ndarray:
        return np.array([float(row["x_mm"]), float(row["y_mm"])])

    pairs: list[tuple[np.ndarray, np.ndarray]] = []
    unused = list(robot)
    for row in camera:
        if not unused:
            break
        nearest = min(unused, key=lambda r: float(np.linalg.norm(xy(r) - xy(row))))
        if np.linalg.norm(xy(nearest) - xy(row)) <= REFINE_PAIR_MM:
            unused.remove(nearest)
            pairs.append((xy(row), xy(nearest)))
    if len(pairs) < REFINE_MIN_PAIRS:
        raise ValueError(
            f"Found {len(pairs)} camera/robot pair(s); need at least "
            f"{REFINE_MIN_PAIRS}. For each block press Y, then touch its top "
            "center with the TCP and press C."
        )
    cam_xy = np.array([p[0] for p in pairs])
    robot_xy = np.array([p[1] for p in pairs])
    before = np.linalg.norm(robot_xy - cam_xy, axis=1)

    correction = fit_similarity(cam_xy, robot_xy)
    after = np.linalg.norm(project(correction, cam_xy) - robot_xy, axis=1)
    held_out = []
    for i in range(len(pairs)):
        keep = [j for j in range(len(pairs)) if j != i]
        fit = fit_similarity(cam_xy[keep], robot_xy[keep])
        held_out.append(float(np.linalg.norm(project(fit, cam_xy[i:i + 1])[0] - robot_xy[i])))

    print(f"Using {len(pairs)} camera/robot pairs:")
    for (c, r), e0, e1 in zip(pairs, before, after):
        print(f"  camera ({c[0]:6.1f}, {c[1]:7.1f}) robot ({r[0]:6.1f}, {r[1]:7.1f}) "
              f"| error {e0:5.1f} -> {e1:4.1f} mm")
    angle = np.degrees(np.arctan2(correction[1, 0], correction[0, 0]))
    scale = float(np.hypot(correction[0, 0], correction[1, 0]))
    print(f"Correction: rotate {angle:+.2f} deg, scale {scale:.4f}, "
          f"shift ({correction[0, 2]:+.1f}, {correction[1, 2]:+.1f}) mm")
    print(f"Error: {before.mean():.1f} mm before -> {after.mean():.1f} mm after "
          f"(on points left out of the fit: {np.mean(held_out):.1f} mm)")
    if np.mean(held_out) >= before.mean():
        raise ValueError("The correction doesn't help on held-out points; "
                         "calibration left unchanged. Record more pairs.")

    data["drop_sets"] = archive_pairs(data, coords_csv)
    homography = correction @ np.asarray(data["pixel_to_robot_xy"])
    homography /= homography[2, 2]
    data.setdefault("pixel_to_robot_xy_markers", data["pixel_to_robot_xy"])
    data["pixel_to_robot_xy"] = homography.tolist()
    data["updated_utc"] = datetime.now(timezone.utc).isoformat(timespec="seconds")
    data.setdefault("refinements", []).append({
        "updated_utc": data["updated_utc"],
        "pairs": [{"camera_xy_mm": c.tolist(), "robot_xy_mm": r.tolist()} for c, r in pairs],
        "correction": correction.tolist(),
        "mean_error_before_mm": float(before.mean()),
        "mean_error_after_mm": float(after.mean()),
        "held_out_error_mm": float(np.mean(held_out)),
    })
    _write_calibration(path, data)
    print(f"Saved refined calibration to {path}. Camera rows saved from now on "
          "use the refined map; older ones are ignored by the next refine.")


def check_camera_shift(detections: list[dict], calibration: dict, warned: bool) -> bool:
    """Warn once if a calibration marker moved in the image since calibrating.

    Returns whether the warning has been shown.
    """
    saved = {m["id"]: np.asarray(m["image_xy"]) for m in calibration["markers"]}
    shifts = [float(np.linalg.norm(m["center"] - saved[m["id"]]))
              for m in detections if m["id"] in saved]
    if warned or not shifts or max(shifts) <= CAMERA_SHIFT_WARN_PX:
        return warned
    print(f"WARNING: a calibration marker moved {max(shifts):.0f} px since "
          "calibrating (camera or marker bumped?). Positions may be off; "
          "recalibrate the table (press T twice).")
    return True


def aruco_border(detections: list[dict], fallback: np.ndarray) -> np.ndarray:
    """Convex hull around the four calibration markers' outer corners.

    Uses the live markers when all four are visible, otherwise ``fallback``
    (the last good border) so a briefly occluded marker doesn't drop blocks.
    """
    corners = [
        marker["corners"] for marker in detections
        if marker["id"] in MARKER_ROBOT_COORDS_MM
    ]
    if len(corners) < len(MARKER_ROBOT_COORDS_MM):
        return fallback
    return cv2.convexHull(np.concatenate(corners).astype(np.float32))


class BlockTracker:
    """Suppress flickering noise by only reporting blocks seen in several
    consecutive frames near the same image position.

    A block is only followed by a track of its own color. With ``yaw_of``, a
    function giving a block's angle, each reported block also gets a stack
    ``level`` voted over those frames, since a single frame can misjudge one, and
    ``steady_yaw``, the average over the same frames without outliers (None
    without any), and ``yaw_ready``: that angle has held still long enough to
    pick by.

    Each reported block gets ``steady_contact_xy``: the median ``contact_xy``
    over the last ``confirm_frames`` frames, using only frames where the top
    face was found, since the no-top-face fallback can be off by about half
    the block's height. ``steady_top_xy`` is the matching median of the raw
    segmented top-face centers. Each is None until at least half of those
    frames found the top face.
    """

    def __init__(self, confirm_frames: int, max_jump_px: float = 25.0, yaw_of=None,
                 yaw_stable_deg: float = YAW_STABLE_DEG,
                 yaw_min_agreement: float = YAW_MIN_AGREEMENT):
        self.confirm_frames = confirm_frames
        self.max_jump_px = max_jump_px
        self.yaw_of = yaw_of
        self.yaw_stable_deg = yaw_stable_deg
        self.yaw_min_agreement = yaw_min_agreement
        self.tracks: list[dict] = []

    def update(self, blocks: list[dict]) -> list[dict]:
        unmatched = list(self.tracks)
        tracks = []
        for block in blocks:
            center = np.asarray(block["center_xy"])
            hits = 1
            history: deque = deque(maxlen=self.confirm_frames)
            top_history: deque = deque(maxlen=self.confirm_frames)
            yaws: deque = deque(maxlen=self.confirm_frames)
            levels: deque = deque(maxlen=self.confirm_frames)
            same_color = [t for t in unmatched if t["block"]["color"] == block["color"]]
            if same_color:
                track = min(same_color, key=lambda t: np.linalg.norm(t["center"] - center))
                if np.linalg.norm(track["center"] - center) <= self.max_jump_px:
                    unmatched = [t for t in unmatched if t is not track]
                    hits, history, yaws = track["hits"] + 1, track["history"], track["yaws"]
                    top_history = track["top_history"]
                    levels = track["levels"]
            history.append(block["contact_xy"] if block["top_found"] else None)
            top_history.append(block.get("raw_top_xy", block["top_xy"])
                               if block["top_found"] else None)
            if "level" in block:
                levels.append(block["level"])
                block["level"] = int(np.median(levels))
                block["height_mm"] = block["level"] * CUBE_SIDE_MM
            if self.yaw_of is not None and block["top_found"]:
                yaws.append((self.yaw_of(block), block.get("confidence", 1.0)))
            block["steady_yaw"], block["yaw_ready"] = None, False
            if yaws:
                yaw, spread, agreeing = robust_yaw(*zip(*yaws))
                block["steady_yaw"] = yaw
                block["yaw_ready"] = (spread <= self.yaw_stable_deg
                                      and agreeing >= self.yaw_min_agreement * self.confirm_frames)
            top_samples = [xy for xy in history if xy is not None]
            block["steady_contact_xy"] = (
                tuple(float(v) for v in np.median(top_samples, axis=0))
                if 2 * len(top_samples) >= self.confirm_frames else None
            )
            top_samples = [xy for xy in top_history if xy is not None]
            block["steady_top_xy"] = (
                tuple(float(v) for v in np.median(top_samples, axis=0))
                if 2 * len(top_samples) >= self.confirm_frames else None
            )
            tracks.append({"center": center, "hits": hits, "history": history,
                           "top_history": top_history,
                           "yaws": yaws, "levels": levels, "block": block})
        self.tracks = tracks
        return [t["block"] for t in tracks if t["hits"] >= self.confirm_frames]


def map_xy(point: tuple[float, float], homography: np.ndarray) -> tuple[float, float]:
    transformed = cv2.perspectiveTransform(
        np.asarray([[[point[0], point[1]]]], dtype=np.float32), homography
    )[0, 0]
    return float(transformed[0]), float(transformed[1])
