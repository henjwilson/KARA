"""A synthetic camera frame of the table: the four markers where the saved
calibration saw them, and cubes drawn with the calibration's own camera model,
so the real vision pipeline finds them where a real camera would."""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np

import core  # noqa: F401  (puts OpenCV/ on the import path)
from cube_pose import CUBE_SIDE_MM, CubeCamera, _column

TABLE_GRAY = 28
COLORS = {"yellow": ((0, 220, 255), (0, 140, 170)), "red": ((40, 40, 230), (20, 20, 140))}
# Two yellow blocks and a red one, all inside the markers: (color, X mm, Y mm, yaw deg).
BLOCKS = [("yellow", 200.0, -100.0, 20.0), ("red", 230.0, 60.0, 0.0),
          ("yellow", 180.0, 150.0, 40.0)]
FRAME_PERIOD_S = 1 / 30


def render(calibration_path: Path, cubes: list[tuple[str, float, float, float]],
           markers: bool = True) -> np.ndarray:
    data = json.loads(calibration_path.read_text())
    width, height = data["image_size"]
    frame = np.full((height, width, 3), TABLE_GRAY, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, f"DICT_{data['dictionary']}"))
    for marker in data["markers"] if markers else []:
        corners = np.asarray(marker["image_corners"], np.float32)
        center = corners.mean(axis=0)
        quiet = (corners - center) * 1.6 + center
        cv2.fillConvexPoly(frame, np.rint(quiet).astype(np.int32), (255, 255, 255))
        image = cv2.aruco.generateImageMarker(dictionary, marker["id"], 120)
        source = np.float32([[0, 0], [119, 0], [119, 119], [0, 119]])
        warp = cv2.getPerspectiveTransform(source, corners)
        warped = cv2.warpPerspective(image, warp, (width, height), borderValue=255)
        mask = cv2.warpPerspective(np.full_like(image, 255), warp, (width, height))
        frame[mask > 0] = cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR)[mask > 0]
    camera = CubeCamera(np.asarray(data["pixel_to_robot_xy"]), (width, height))
    for color, x, y, yaw in cubes:
        corners = camera.project(_column(np.array([x, y, np.radians(yaw)]), CUBE_SIDE_MM,
                                         CUBE_SIDE_MM))
        top_color, side_color = COLORS[color]
        hull = cv2.convexHull(corners.astype(np.float32))
        cv2.fillConvexPoly(frame, np.rint(hull).astype(np.int32), side_color, cv2.LINE_AA)
        cv2.fillConvexPoly(frame, np.rint(corners[4:]).astype(np.int32), top_color, cv2.LINE_AA)
    return frame


class StillCamera:
    """Stands in for cv2.VideoCapture: delivers ``frame`` at about 30 fps."""

    def __init__(self, frame: np.ndarray) -> None:
        self.frame = frame
        self.released = threading.Event()

    def isOpened(self) -> bool:  # noqa: N802
        return not self.released.is_set()

    def read(self):
        time.sleep(FRAME_PERIOD_S)
        return True, self.frame.copy()

    def release(self) -> None:
        self.released.set()


class StillCameraFactory:
    """The ``open_camera`` callable a Station takes; remembers every camera it made."""

    def __init__(self, frame: np.ndarray) -> None:
        self.frame = frame
        self.cameras: list[StillCamera] = []

    def __call__(self, device: int, width: int, height: int) -> StillCamera:
        camera = StillCamera(self.frame)
        self.cameras.append(camera)
        return camera
