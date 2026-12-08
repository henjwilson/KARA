"""Top-face centers: what drop calibration measures and Seek maps, and how
historical pairs logged without one get it back from their own camera."""

from __future__ import annotations

import csv
import hashlib
import json
import math
import re
import shutil

import cv2
import numpy as np
import pytest
from conftest import REPO, wait_for

from core.calibration import CSV_HEADER, append_rows, timestamp
from core.vision import Measurement
from cube_pose import CUBE_SIDE_MM, CubeCamera
from drop_pairs import camera_snapshot, reconstructed_pixel
from table_map import map_xy
from util import detect_colored_blocks

REFERENCE_IMAGE = REPO / "kara-20261208-012408.png"
REFERENCE_CSV = REPO / "KARA-top-center-roundtrip.csv"
BACKUP = REPO / "programs" / "calibration_backups" / "2026-12-08-before-top-center-reconstruction"
# The calibration in use when the reference image was taken.
REFERENCE_CALIBRATION = BACKUP / "historical_calibrations" / "2026-12-08T07-53-59Z.json"
V2 = REPO / "programs" / "drop_profiles" / "V2"


def digest(folder) -> dict[str, str]:
    return {str(p.relative_to(folder)): hashlib.sha1(p.read_bytes()).hexdigest()
            for p in sorted(folder.rglob("*")) if p.is_file()}


def test_saved_world_points_reproject_onto_the_measured_top_faces():
    """The reconstruction used for old pairs, checked on a real capture: each
    block's legacy world point, projected through the camera at top-face
    height, lands on the top face the camera actually segmented."""
    if not (REFERENCE_IMAGE.is_file() and REFERENCE_CSV.is_file()):
        pytest.skip("the reference capture is not in the repository root")
    calibration = json.loads(REFERENCE_CALIBRATION.read_text())
    homography = np.asarray(calibration["pixel_to_robot_xy"], dtype=float)
    camera = CubeCamera(homography, tuple(calibration["image_size"]))
    blocks = [b for b in detect_colored_blocks(cv2.imread(str(REFERENCE_IMAGE)), camera=camera,
                                               colors=("yellow", "red", "green", "blue"))
              if b["top_found"]]
    snapshot = camera_snapshot(calibration)
    errors = []
    with REFERENCE_CSV.open(newline="") as stream:
        reference = list(csv.DictReader(stream))
    for row in reference:
        measured = (float(row["measured_u_px"]), float(row["measured_v_px"]))
        block = min(blocks, key=lambda b: math.dist(b["raw_top_xy"], measured))
        assert math.dist(block["raw_top_xy"], measured) < 0.01
        level = int(row["level"])
        world = map_xy(block["contact_xy"], homography)
        pixel = reconstructed_pixel({"camera_xy_mm": world, "level": level}, snapshot)
        height = (level + 1) * CUBE_SIDE_MM
        errors.append(float(np.linalg.norm(camera.on_plane(pixel, height)
                                           - camera.on_plane(measured, height))))
    assert len(errors) == len(reference) == 43
    assert np.mean(errors) < 1.0 and max(errors) < 2.0


def test_v2_history_is_reconstructed_and_new_measurements_join_it(
        window, vision_ready, data_paths, qtbot):
    station = vision_ready
    before = digest(V2)
    shutil.copytree(V2, data_paths.drop_profiles / "V2")
    profile = data_paths.drop_profiles / "V2"

    station.select_drop_profile("V2")
    wait_for(lambda: "155 reconstructed from their camera, 0 estimated"
             in station.state().vision.correction_message, 15, qtbot, "V2's correction")
    assert station.state().vision.correction_ok
    # V2 keeps gaining measured drops; the historical ones are all reconstructed.
    message = station.state().vision.correction_message
    pairs, measured = (int(n) for n in re.search(
        r"from (\d+) pairs \(top-face pixels: (\d+) measured", message).groups())
    assert pairs == measured + 155

    # A drop measured now is located by its top face: its logged world point
    # projects straight back onto the top-face pixel it was measured at.
    request = Measurement((200.0, -100.0), 0, samples=5, timeout_s=10.0)
    station._hand_measurement(request)
    wait_for(request.done.is_set, 15, qtbot, "the measurement")
    x, y, yaw, px, py, *_ = request.result
    projected = station.vision.cube_camera.project(np.array([x, y, CUBE_SIDE_MM]))
    assert np.allclose(projected, (px, py), atol=1e-6)
    assert math.dist((x, y), (200.0, -100.0)) < 3.0

    # Logged as a pair, it joins the historical ones as a measured pixel.
    release = [x, y, 0.0, *json.loads((profile / "drop_sets.json").read_text())[0]["pairs"][0]
               ["release_rpy_deg"]]
    calibration = json.loads(data_paths.calibration.read_text())
    stamp = timestamp()
    rows = [(stamp, *release, "robot", 0, "", "", "", "", "", ""),
            (stamp, x, y, 0.0, "", yaw, "", "camera", 0, px, py, 0.0, 5, "[]",
             json.dumps(camera_snapshot(calibration)))]
    assert all(len(row) == len(CSV_HEADER) for row in rows)
    assert append_rows(profile / "drops.csv", rows)
    station.reload()
    wait_for(lambda: f"from {pairs + 1} pairs (top-face pixels: {measured + 1} measured, "
             "155 reconstructed"
             in station.state().vision.correction_message, 15, qtbot, "the new pair")

    # Without the cameras of their sets, the same pairs can only be estimated,
    # and say so.
    sets = json.loads((profile / "drop_sets.json").read_text())
    for drop_set in sets:
        del drop_set["calibration_snapshot"]
    (profile / "drop_sets.json").write_text(json.dumps(sets))
    station.reload()
    wait_for(lambda: f"{measured + 1} measured, 0 reconstructed from their camera, 155 estimated"
             in station.state().vision.correction_message, 15, qtbot, "the estimates")
    assert digest(V2) == before
