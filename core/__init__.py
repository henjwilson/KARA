"""KARA's robot, camera and vision logic, free of any GUI.

The vision modules in ``OpenCV/`` import each other by bare name, so that
folder goes on the import path before anything here imports them.
"""

from __future__ import annotations

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
OPENCV_DIR = REPO_ROOT / "OpenCV"

if str(OPENCV_DIR) not in sys.path:
    sys.path.insert(0, str(OPENCV_DIR))
