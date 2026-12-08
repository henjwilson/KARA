"""Keep drop-calibrate pairs usable when the camera map changes.

A pair's release pose is a robot position, so it never goes stale. Its camera
position is in the map of the calibration it was taken with. Each pair set is
stored with where that map put the four marker spots, untouched, so it can be
carried into any later map: the spots are the same physical points, and fitting
one set of them onto the other gives the change between the two maps. Nothing
is rewritten, so a bad calibration can't damage the pairs.
"""

from __future__ import annotations

import csv
import json
from datetime import datetime
from pathlib import Path

import numpy as np

from cube_pose import CUBE_SIDE_MM, FOCAL_PX, CubeCamera
from table_fit import fit_similarity, project

# A camera move fits the spots to about 1 mm; a marker pushed out of place
# fits to tens of mm. Above this limit the map is not the same table layout.
MAX_SPOT_MISFIT_MM = 5.0


def _spot(robot_xy: list[float]) -> tuple[float, float]:
    return (round(robot_xy[0], 2), round(robot_xy[1], 2))


def marker_spots(data: dict) -> dict[tuple[float, float], list[float]]:
    """Where this calibration's map puts each marker's touched spot.

    Keyed by the spot's robot XY rather than the marker ID, because a
    calibration can reassign which marker sits on which spot.
    """
    pixels = np.asarray([m["image_xy"] for m in data["markers"]], dtype=np.float64)
    mapped = project(np.asarray(data["pixel_to_robot_xy"], dtype=np.float64), pixels)
    return {_spot(m["robot_xyz_mm"]): xy.tolist()
            for m, xy in zip(data["markers"], mapped)}


def current_pairs(data: dict, coords_csv: Path) -> list[dict]:
    """Pairs in the CSV taken with this calibration's map.

    Drop calibration writes each pair as a ``robot`` row followed by a
    ``camera`` row with the same timestamp, which is how its pairs are told
    apart from rows saved by hand.
    """
    since = datetime.fromisoformat(data.get("updated_utc", data["created_utc"]))
    rows = []
    if coords_csv.exists():
        with coords_csv.open(newline="", encoding="utf-8") as coords_file:
            rows = [r for r in csv.DictReader(coords_file) if r.get("timestamp")]
    pairs = []
    for robot_row, camera_row in zip(rows, rows[1:]):
        if (robot_row.get("source") != "robot" or camera_row.get("source") != "camera"
                or robot_row["timestamp"] != camera_row["timestamp"]
                or datetime.fromisoformat(robot_row["timestamp"]) < since):
            continue
        pair = {
            "camera_xy_mm": [float(camera_row["x_mm"]), float(camera_row["y_mm"])],
            "camera_pixel_xy": ([float(camera_row["top_px_x"]), float(camera_row["top_px_y"])]
                                if camera_row.get("top_px_x") not in (None, "")
                                and camera_row.get("top_px_y") not in (None, "") else None),
            "camera_fit_error_px": (float(camera_row["fit_error_px"])
                                    if camera_row.get("fit_error_px") not in (None, "") else None),
            "release_xyz_mm": [float(robot_row[k]) for k in ("x_mm", "y_mm", "z_mm")],
            "release_rpy_deg": [float(robot_row[k]) for k in ("rx_deg", "ry_deg", "rz_deg")],
            "level": int(robot_row.get("level") or 0),
        }
        for column, key in (("raw_samples_json", "camera_raw_samples"),
                            ("calibration_snapshot_json", "calibration_snapshot")):
            raw = camera_row.get(column)
            if raw:
                try:
                    pair[key] = json.loads(raw)
                except (TypeError, json.JSONDecodeError):
                    pass
        pairs.append(pair)
    return pairs


def camera_snapshot(data: dict) -> dict:
    """The camera transform of a calibration, enough to project a world point
    into the image it was seen in."""
    return {
        "created_utc": data.get("created_utc"),
        "updated_utc": data.get("updated_utc"),
        "image_size": list(data["image_size"]),
        "pixel_to_robot_xy": data["pixel_to_robot_xy"],
        "camera_model": {"focal_px_at_1280": FOCAL_PX, "cube_side_mm": CUBE_SIDE_MM},
        "markers": [{key: m.get(key) for key in ("id", "image_xy", "robot_xyz_mm")}
                    for m in data["markers"]],
    }


def archive_pairs(data: dict, coords_csv: Path) -> list[dict]:
    """Stored pair sets plus this map's pairs; call before the map changes.
    Each set keeps the camera it was measured with, so pairs without a
    measured pixel can be reprojected to their top-face pixel later."""
    drop_sets = list(data.get("drop_sets", []))
    pairs = current_pairs(data, coords_csv)
    if pairs:
        spots = [{"spot_mm": list(spot), "map_xy_mm": xy}
                 for spot, xy in marker_spots(data).items()]
        drop_sets.append({"spots": spots, "pairs": pairs,
                          "calibration_snapshot": camera_snapshot(data)})
    return drop_sets


def reconstructed_pixel(pair: dict, snapshot: dict) -> list[float]:
    """Top-face pixel of a pair logged without one, in the view of the camera
    it was measured with: its world XY is the table point under the top face,
    whose center is (level + 1) cube sides above it."""
    model = snapshot.get("camera_model", {})
    side = float(model.get("cube_side_mm", CUBE_SIDE_MM))
    camera = CubeCamera(np.asarray(snapshot["pixel_to_robot_xy"], dtype=float),
                        tuple(int(v) for v in snapshot["image_size"]), side_mm=side,
                        focal_px=float(model.get("focal_px_at_1280", FOCAL_PX)))
    x, y = pair["camera_xy_mm"]
    pixel = camera.project(np.array([x, y, (int(pair.get("level", 0)) + 1) * side]))
    return [float(pixel[0]), float(pixel[1])]


def _pixel_in_current_view(pair: dict, calibration: dict) -> list[float] | None:
    """Carry a measured raw pixel into this calibration's camera view.

    Pixels remain exact when the view is unchanged. If the camera moved or
    resolution changed, use each pair's saved camera model to carry its 3-D
    top-center through robot coordinates and project it into the current view.
    Old archives without a snapshot fall back to the map-space estimate.
    """
    pixel = pair.get("camera_pixel_xy")
    snapshot = pair.get("calibration_snapshot")
    if pixel is None or not isinstance(snapshot, dict):
        return None
    try:
        old_size = tuple(int(v) for v in snapshot["image_size"])
        new_size = tuple(int(v) for v in calibration["image_size"])
        old_markers = {int(m["id"]): np.asarray(m["image_xy"], dtype=float)
                       for m in snapshot["markers"]}
        new_markers = {int(m["id"]): np.asarray(m["image_xy"], dtype=float)
                       for m in calibration["markers"]}
        same_size = old_size == new_size
        same_view = (same_size and old_markers.keys() == new_markers.keys()
                     and max(float(np.linalg.norm(old_markers[i] - new_markers[i]))
                             for i in old_markers) <= 1.0)
        if same_view:
            return [float(pixel[0]), float(pixel[1])]

        model_data = snapshot.get("camera_model", {})
        side = float(model_data.get("cube_side_mm", CUBE_SIDE_MM))
        old_camera = CubeCamera(
            np.asarray(snapshot["pixel_to_robot_xy"], dtype=float), old_size,
            side_mm=side,
            focal_px=float(model_data.get("focal_px_at_1280", FOCAL_PX)))
        new_camera = CubeCamera(np.asarray(calibration["pixel_to_robot_xy"], dtype=float),
                                new_size)
        level = int(pair.get("level", 0))
        height = (level + 1) * side
        xy = old_camera.on_plane(np.asarray(pixel, dtype=float), height)
        carried = new_camera.project(np.array([xy[0], xy[1], height]))
        if not np.isfinite(carried).all():
            return None
        return [float(carried[0]), float(carried[1])]
    except (KeyError, TypeError, ValueError, IndexError, np.linalg.LinAlgError):
        return None


def carried_pixel(pair: dict, drop_set: dict, data: dict) -> tuple[list[float] | None, str]:
    """A stored pair's top-face pixel in this calibration's view and where it
    came from: ``measured``, ``reconstructed`` from the camera of its own set,
    or ``none`` when neither is stored."""
    pixel = _pixel_in_current_view(pair, data)
    if pixel is not None:
        return pixel, "measured"
    snapshot = drop_set.get("calibration_snapshot")
    if pair.get("camera_pixel_xy") is None and isinstance(snapshot, dict):
        try:
            rebuilt = {"camera_pixel_xy": reconstructed_pixel(pair, snapshot),
                       "calibration_snapshot": snapshot, "level": pair.get("level", 0)}
        except (KeyError, TypeError, ValueError, np.linalg.LinAlgError):
            return None, "none"
        pixel = _pixel_in_current_view(rebuilt, data)
        if pixel is not None:
            return pixel, "reconstructed"
    return None, "none"


def carried_pairs(data: dict) -> tuple[list[list[float]], list[list[float]], list[int],
                                       list[list[float] | None], list[list[float] | None],
                                       list[str]]:
    """Stored pairs in this calibration's map: camera XY, release XYZ, level,
    release orientation (None for pairs stored without it), top-face pixel in
    this view (None if neither measured nor reconstructable) and that pixel's
    source (see ``carried_pixel``).

    A set whose spots don't fit is left out, and stays stored: it applies
    again once the markers are back.
    """
    now = marker_spots(data)
    camera, release, levels, orientations, pixels, sources = [], [], [], [], [], []
    for drop_set in data.get("drop_sets", []):
        then = {_spot(s["spot_mm"]): s["map_xy_mm"] for s in drop_set["spots"]}
        if set(then) != set(now):
            print(f"Skipping {len(drop_set['pairs'])} stored drop pairs: they were "
                  "taken with different marker coordinates.")
            continue
        source = np.asarray([then[spot] for spot in now], dtype=np.float64)
        target = np.asarray(list(now.values()), dtype=np.float64)
        change = fit_similarity(source, target)
        misfit = float(np.linalg.norm(project(change, source) - target, axis=1).max())
        if misfit > MAX_SPOT_MISFIT_MM:
            print(f"Skipping {len(drop_set['pairs'])} stored drop pairs: the markers "
                  f"are up to {misfit:.0f} mm from where they were, not just the "
                  "camera. Put them back and recalibrate to use these pairs again.")
            continue
        points = np.asarray([p["camera_xy_mm"] for p in drop_set["pairs"]], dtype=np.float64)
        camera += project(change, points).tolist()
        release += [p["release_xyz_mm"] for p in drop_set["pairs"]]
        levels += [p.get("level", 0) for p in drop_set["pairs"]]
        orientations += [p.get("release_rpy_deg") for p in drop_set["pairs"]]
        for pair in drop_set["pairs"]:
            pixel, source = carried_pixel(pair, drop_set, data)
            pixels.append(pixel)
            sources.append(source)
    return camera, release, levels, orientations, pixels, sources
