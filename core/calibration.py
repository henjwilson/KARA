"""Table calibration and the coordinate log it learns from.

``cartesian_coords.csv`` holds robot rows (poses saved by hand, drop releases)
and camera rows (blocks the camera measured). Rows are only ever appended.
"""

from __future__ import annotations

import csv
import json
import logging
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np

import core  # noqa: F401  (puts OpenCV/ on the import path)
from drop_pairs import carried_pairs, current_pairs
from placement import table_z
from table_map import CALIBRATION_FRAMES, MARKER_ROBOT_COORDS_MM, map_xy

log = logging.getLogger(__name__)

CSV_HEADER = ("timestamp", "x_mm", "y_mm", "z_mm", "rx_deg", "ry_deg", "rz_deg", "source", "level")


def timestamp() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def append_rows(path: Path, rows: list[tuple]) -> bool:
    """Append rows to the coordinate log, first bringing an older header up to
    date. False, with the reason logged, if it can't be written."""
    try:
        if not path.exists() or path.stat().st_size == 0:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(",".join(CSV_HEADER) + "\n", encoding="utf-8")
        else:
            text = path.read_text(encoding="utf-8")
            header, _, rest = text.partition("\n")
            columns = header.rstrip("\r").split(",")
            missing = [c for c in CSV_HEADER if c not in columns]
            fixed = ",".join(columns + missing) + "\n" + rest if missing else text
            if not fixed.endswith("\n"):
                fixed += "\n"
            if fixed != text:
                path.write_text(fixed, encoding="utf-8")
        with path.open("a", newline="", encoding="utf-8") as coords_file:
            csv.writer(coords_file).writerows(rows)
    except OSError as exc:
        log.error("Could not save coordinates to %s: %s", path, exc)
        return False
    return True


def save_pose(path: Path, pose: list[float]) -> bool:
    if append_rows(path, [(timestamp(), *pose, "robot")]):
        log.info("Coordinates saved to %s", path)
        return True
    return False


def save_yellow(path: Path, blocks: list[dict], calibration: dict | None) -> int:
    """Log the table point under each tracked yellow block; how many were saved."""
    yellow = [b for b in blocks if b["color"] == "yellow"]
    if calibration is None or not yellow:
        log.warning("No yellow block found inside the blue box.")
        return 0
    homography = calibration["pixel_to_robot_xy"]
    z_plane = np.asarray(calibration["table_z_plane"], dtype=float)
    points = [map_xy(b["steady_contact_xy"] or b["contact_xy"], homography) for b in yellow]
    stamp = timestamp()
    rows = [(stamp, x, y, table_z(z_plane, x, y), "", "", "", "camera") for x, y in points]
    if not append_rows(path, rows):
        return 0
    for index, (x, y) in enumerate(points, start=1):
        log.info("Yellow %d (top center): X=%8.2f   Y=%8.2f", index, x, y)
    log.info("Saved %d camera point(s) to %s", len(points), path)
    return len(points)


class TableCalibrator:
    """Collects the four markers' corners over CALIBRATION_FRAMES frames.

    Only frames that show all four markers count, so a hand passing through
    can't skew the average.
    """

    def __init__(self) -> None:
        self._samples: dict[int, list[np.ndarray]] | None = None

    @property
    def active(self) -> bool:
        return self._samples is not None

    @property
    def progress(self) -> int:
        samples = self._samples
        return 0 if samples is None else max(len(c) for c in samples.values())

    def start(self) -> None:
        self._samples = {i: [] for i in MARKER_ROBOT_COORDS_MM}

    def cancel(self) -> None:
        self._samples = None

    def feed(self, detections: list[dict]) -> dict[int, np.ndarray] | None:
        """Add a frame's markers; the averaged corners once there are enough."""
        samples = self._samples
        if samples is None:
            return None
        visible = {m["id"]: m["corners"] for m in detections if m["id"] in samples}
        if len(visible) < len(samples):
            return None
        for marker_id, corners in visible.items():
            samples[marker_id].append(corners)
        if max(len(c) for c in samples.values()) < CALIBRATION_FRAMES:
            return None
        self._samples = None
        return {i: np.mean(c, axis=0) for i, c in samples.items()}


@dataclass(frozen=True)
class CalibrationInfo:
    exists: bool
    summary: str
    carried_pairs: int = 0
    current_pairs: int = 0
    stored_pairs: int = 0


def calibration_info(calibration_path: Path, coords_csv: Path) -> CalibrationInfo:
    """What the saved calibration file says about itself, for display."""
    if not calibration_path.is_file():
        return CalibrationInfo(False, "No table calibration saved yet.")
    try:
        data = json.loads(calibration_path.read_text(encoding="utf-8"))
        width, height = data["image_size"]
        lines = [
            f"Made {data.get('created_utc', '?')} at {width}x{height}, "
            f"DICT_{data.get('dictionary', '?')}",
            f"Marker size {data.get('marker_size_mm', 0):.1f} mm; touched points vs camera "
            f"{data.get('touch_rms_mm', 0):.1f} mm RMS; squareness "
            f"{data.get('corner_rms_mm', 0):.2f} mm RMS; table plane "
            f"{data.get('table_z_rms_mm', 0):.2f} mm RMS",
        ]
        if data.get("refinements"):
            last = data["refinements"][-1]
            lines.append(f"Refined {len(data['refinements'])}x, last {last['updated_utc']}: "
                         f"{last['mean_error_before_mm']:.1f} -> "
                         f"{last['mean_error_after_mm']:.1f} mm")
        stored = sum(len(s["pairs"]) for s in data.get("drop_sets", []))
        carried = len(carried_pairs(data)[0]) if data.get("version") == 3 else 0
        current = len(current_pairs(data, coords_csv)) if data.get("version") == 3 else 0
    except (OSError, ValueError, KeyError, TypeError) as exc:
        return CalibrationInfo(True, f"Calibration file unreadable: {exc}")
    return CalibrationInfo(True, "\n".join(lines), carried, current, stored)
