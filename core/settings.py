"""User preferences, the limits they're held to, and where the data lives.

Preferences are saved as JSON in the user's app folder (``~/.kara``, or the
file named by ``KARA_SETTINGS``). Calibration data stays with the repo, in
``DataPaths``, and is never written here. Every number a user can change has
limits in ``LIMITS``; a value outside them is refused, and in a settings file
it is replaced by the default.
"""

from __future__ import annotations

import copy
import json
import logging
import math
import os
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path

from core import OPENCV_DIR, REPO_ROOT

log = logging.getLogger(__name__)

SETTINGS_ENV = "KARA_SETTINGS"
DEFAULT_SETTINGS_PATH = Path.home() / ".kara" / "settings.json"

DICTIONARIES = ("4X4_50", "4X4_100", "5X5_100", "6X6_250", "7X7_1000")
BLOCK_COLORS = ("yellow", "red", "green", "blue")
FRAMES = ("WRF", "TRF")
# Red blocks are let go here, WRF mm and deg: beside the base, opposite home.
RED_DROP_POSE = [8.32, -196.84, 279.01, -88.92, -20.68, -88.31]


@dataclass
class CameraSettings:
    device: int = 0
    width: int = 1280
    height: int = 720


@dataclass
class VisionSettings:
    dictionary: str = "4X4_50"
    # Printed marker side; 0 measures it from the touched points.
    marker_size_mm: float = 0.0
    # Frames a block must be seen before the robot goes to it.
    confirm_frames: int = 10
    max_jump_px: float = 25.0
    min_area_px: float = 400.0
    min_fill: float = 0.6
    # How far outside the blue border (px) a block's center may sit and count.
    border_margin_px: float = 30.0
    yaw_stable_deg: float = 2.5
    yaw_min_agreement: float = 0.6
    # Use only the most recent N drop-calibrate pairs; 0 uses all.
    drop_pairs: int = 0
    show_markers: bool = True
    show_border: bool = True
    show_reach: bool = True
    show_blocks: bool = True
    show_labels: bool = True
    show_ignored: bool = True
    show_hud: bool = True


@dataclass
class SeekSettings:
    colors: list[str] = field(default_factory=lambda: ["yellow", "red"])
    # Where each color is let go: None is home, otherwise a WRF pose.
    drops: dict[str, list[float] | None] = field(default_factory=lambda: {
        "yellow": None, "red": list(RED_DROP_POSE), "green": None, "blue": None})
    # Matches drop calibration's default, so picks use the orientations its
    # placements were checked with.
    safe_height_mm: float = 50.0
    move_speed: float = 0.3
    # Near the table, and while carrying the block, move slowly.
    slow_speed: float = 0.1
    # Let the arm stop swaying before the jaws close on the block.
    grip_settle_s: float = 1.5
    # A block within this distance of one already visited is the same block.
    visited_radius_mm: float = 25.0
    # A visited spot empty for this many frames is forgotten, so a new block
    # placed there gets picked up.
    forget_after_frames: int = 30
    pick_stacked: bool = True
    dry_run: bool = False
    # Degrees added to J1 on every pick, turning the pick about the base axis:
    # for when the arm sits turned from where the drop pairs were recorded.
    j1_offset_deg: float = 0.0


@dataclass
class DropCalSettings:
    points: int = 30
    safe_height_mm: float = 50.0
    stop_height_mm: float = 10.0
    level: int = 0
    # Fraction of full speed for travel and joint moves. Slow: hard starts and
    # stops make the steppers skip.
    move_speed: float = 0.15
    # Near the table, and while carrying or releasing the block.
    slow_speed: float = 0.06
    # The active drop-calibration profile.
    profile: str = "Default"


@dataclass
class JogSettings:
    speed: float = 0.15
    accel: float = 0.30
    frame: str = "WRF"
    rx_free: bool = False


@dataclass
class ConnectionSettings:
    host: str = "127.0.0.1"
    port: int = 5001
    # Empty leaves it to parol6: PAROL6_COM_PORT or ~/.parol6/com_port.txt.
    serial_port: str = ""
    simulator: bool = False
    auto_connect: bool = True


@dataclass
class VoiceSettings:
    # Empty is the system's default input.
    microphone: str = ""
    spoken_replies: bool = True


@dataclass
class Settings:
    camera: CameraSettings = field(default_factory=CameraSettings)
    vision: VisionSettings = field(default_factory=VisionSettings)
    seek: SeekSettings = field(default_factory=SeekSettings)
    drop: DropCalSettings = field(default_factory=DropCalSettings)
    jog: JogSettings = field(default_factory=JogSettings)
    connection: ConnectionSettings = field(default_factory=ConnectionSettings)
    voice: VoiceSettings = field(default_factory=VoiceSettings)


# Safety limits, kept apart from the preferences they bound.
LIMITS: dict[str, tuple[float, float]] = {
    "camera.device": (0, 16),
    "camera.width": (320, 3840),
    "camera.height": (240, 2160),
    "vision.marker_size_mm": (0.0, 200.0),
    "vision.confirm_frames": (2, 60),
    "vision.max_jump_px": (2.0, 200.0),
    "vision.min_area_px": (50.0, 20000.0),
    "vision.min_fill": (0.1, 1.0),
    "vision.border_margin_px": (0.0, 200.0),
    "vision.yaw_stable_deg": (0.5, 20.0),
    "vision.yaw_min_agreement": (0.1, 1.0),
    "vision.drop_pairs": (0, 10000),
    "seek.safe_height_mm": (20.0, 150.0),
    "seek.move_speed": (0.02, 1.0),
    "seek.slow_speed": (0.02, 0.5),
    "seek.grip_settle_s": (0.0, 10.0),
    "seek.visited_radius_mm": (5.0, 100.0),
    "seek.forget_after_frames": (1, 600),
    "seek.j1_offset_deg": (-5.0, 5.0),
    "drop.points": (1, 200),
    "drop.safe_height_mm": (20.0, 150.0),
    "drop.stop_height_mm": (2.0, 100.0),
    "drop.level": (0, 3),
    "drop.move_speed": (0.02, 0.5),
    "drop.slow_speed": (0.02, 0.3),
    "jog.speed": (0.05, 1.0),
    "jog.accel": (0.05, 1.0),
    "connection.port": (1, 65535),
}
CHOICES: dict[str, tuple[str, ...]] = {
    "vision.dictionary": DICTIONARIES,
    "jog.frame": FRAMES,
}
# A drop pose must lie in this box (mm), well above the table, with angles
# in [-180, 180].
DROP_POSE_XYZ_MM = ((-600.0, 600.0), (-600.0, 600.0), (50.0, 600.0))


class SettingError(ValueError):
    pass


def check(key: str, value):
    """``value`` for setting ``key`` (``section.name``), or SettingError."""
    section, name = key.split(".")
    default = getattr(getattr(Settings(), section), name)
    if isinstance(default, bool):
        if not isinstance(value, bool):
            raise SettingError(f"{key} must be true or false")
        return value
    if isinstance(default, int):
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or value != int(value)):
            raise SettingError(f"{key} must be a whole number")
        value = int(value)
    elif isinstance(default, float):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise SettingError(f"{key} must be a number")
        value = float(value)
        if not math.isfinite(value):
            raise SettingError(f"{key} must be a finite number")
    elif isinstance(default, str):
        if not isinstance(value, str):
            raise SettingError(f"{key} must be text")
    if key in LIMITS:
        low, high = LIMITS[key]
        if not low <= value <= high:
            raise SettingError(f"{key} must be between {low:g} and {high:g}")
    if key in CHOICES and value not in CHOICES[key]:
        raise SettingError(f"{key} must be one of {', '.join(CHOICES[key])}")
    if key == "seek.colors":
        if not isinstance(value, list) or any(c not in BLOCK_COLORS for c in value):
            raise SettingError(f"seek.colors must list colors from {', '.join(BLOCK_COLORS)}")
        value = [c for c in BLOCK_COLORS if c in value]
    if key == "seek.drops":
        if not isinstance(value, dict) or set(value) != set(BLOCK_COLORS):
            raise SettingError("seek.drops needs a destination for every color")
        value = {color: check_drop_pose(pose) for color, pose in value.items()}
    return value


def check_drop_pose(pose) -> list[float] | None:
    """A drop destination: None for home, or a WRF pose inside the allowed box."""
    if pose is None:
        return None
    if (not isinstance(pose, (list, tuple)) or len(pose) != 6
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in pose)):
        raise SettingError("a drop pose is six numbers: X Y Z (mm) and Rx Ry Rz (deg)")
    pose = [float(v) for v in pose]
    if not all(math.isfinite(v) for v in pose):
        raise SettingError("a drop pose must be finite numbers")
    for axis, value, (low, high) in zip("XYZ", pose, DROP_POSE_XYZ_MM, strict=False):
        if not low <= value <= high:
            raise SettingError(f"drop pose {axis} must be between {low:g} and {high:g} mm")
    if any(not -180.0 <= v <= 180.0 for v in pose[3:]):
        raise SettingError("drop pose angles must be between -180 and 180 deg")
    return pose


@dataclass(frozen=True)
class DataPaths:
    """Calibration and robot data, kept with the repo."""
    calibration: Path = OPENCV_DIR / "table_calibration.json"
    # Poses saved by hand, and the Default profile's drop measurements.
    coords_csv: Path = REPO_ROOT / "programs" / "cartesian_coords.csv"
    reach_map: Path = OPENCV_DIR / "reach_map.npz"
    snapshots: Path = REPO_ROOT / "snapshots"
    # One folder per named drop-calibration profile.
    drop_profiles: Path = REPO_ROOT / "programs" / "drop_profiles"
    # The offline speech model, downloaded on request (not in git).
    speech_model: Path = REPO_ROOT / "models" / "vosk-model-small-en-us-0.15"


class SettingsStore:
    """The settings, loaded from and saved to one JSON file."""

    def __init__(self, path: Path | None = None) -> None:
        self.path = path or Path(os.environ.get(SETTINGS_ENV) or DEFAULT_SETTINGS_PATH)
        self.settings = Settings()
        self.load()

    def load(self) -> None:
        if not self.path.is_file():
            return
        try:
            saved = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            log.warning("Could not read settings from %s (%s); using defaults.", self.path, exc)
            return
        if not isinstance(saved, dict):
            log.warning("Settings file %s is not a JSON object; using defaults.", self.path)
            return
        for section in fields(Settings):
            values = saved.get(section.name, {})
            if not isinstance(values, dict):
                continue
            target = getattr(self.settings, section.name)
            for item in fields(target):
                if item.name not in values:
                    continue
                key = f"{section.name}.{item.name}"
                try:
                    setattr(target, item.name, check(key, values[item.name]))
                except SettingError as exc:
                    log.warning("Ignoring saved setting: %s; using the default.", exc)

    def save(self) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_suffix(".tmp")
            temporary.write_text(json.dumps(asdict(self.settings), indent=2) + "\n",
                                 encoding="utf-8")
            temporary.replace(self.path)
        except OSError as exc:
            log.warning("Could not save settings to %s: %s", self.path, exc)

    def get(self, key: str):
        section, name = key.split(".")
        return copy.deepcopy(getattr(getattr(self.settings, section), name))

    def set(self, key: str, value) -> None:
        """Change one setting and save; SettingError leaves it unchanged."""
        section, name = key.split(".")
        setattr(getattr(self.settings, section), name, check(key, value))
        self.save()

    def snapshot(self, section: str):
        """A copy of one section, so a running job isn't changed under it."""
        return copy.deepcopy(getattr(self.settings, section))
