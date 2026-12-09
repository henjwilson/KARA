"""One read-only picture of the whole station, for display."""

from __future__ import annotations

from dataclasses import dataclass

from core.calibration import CalibrationInfo
from core.camera import CameraStatus
from core.drop_calibration import DropCalStatus
from core.drop_profiles import ProfileStatus
from core.robot import RobotStatus
from core.vision import VisionStatus
from core.voice import VoiceStatus


@dataclass(frozen=True)
class StationState:
    mode: str
    camera: CameraStatus
    vision: VisionStatus
    robot: RobotStatus
    drop: DropCalStatus
    calibration: CalibrationInfo
    profile: ProfileStatus
    connected: bool
    motion_enabled: bool
    busy: bool
    job: str
    stopping: bool
    seeking: bool
    seek_target: str
    visited: int
    unreachable: int
    picked: int
    failed_picks: int
    table_calibrating: bool
    table_progress: int
    confirm_prompt: str
    server: str
    reach_result: str
    voice: VoiceStatus
