# KARA

KARA is a Python toolkit for operating and calibrating a PAROL6 robot arm, with camera based vision and a PySide6 desktop dashboard.

## Desktop dashboard

Run the GUI from the repository root:

```bash
python launch_kara_gui.py
```

Install its UI dependency with `python -m pip install -r requirements-kara-gui.txt`. Camera processing and robot programs may need additional dependencies and hardware configuration. The dashboard includes Camera Station, vision and calibration workflows, seek/pickup controls, and robot operation pages. Keep the hardware emergency stop accessible whenever the robot is powered. Do not treat software stop as a hardware E-stop.

The application is split between `gui/` (window, layout, navigation and feature tabs) and `core/` (shared camera, robot, vision, calibration, jogging and state logic). `OpenCV/` contains camera mapping and processing tools.

## Voice

The Voice page (under Workstation) listens for spoken commands and answers aloud: what the camera sees, how many blocks of a color there are and where the nearest one is, the robot's status and pose, how many it has picked, snapshots, the reach outline, seek (by color, or every color with "clean up the table"), homing, the gripper and a wave. It listens for a set of words rather than exact phrases, so similar wording works: "seek the blue blocks", "find blue" and "pick up the blue ones" all seek blue. Press Turn on voice, then hold M while you speak: the microphone is heard only while M is held, and pressing M cuts off a spoken reply; a reply to an earlier phrase is then only shown, never said (while voice is on, M doesn't start drop calibration). "Wave" homes the arm, then nods the wrist (J5) up and down twice. Seek ends by itself once nothing is left to pick, and says so. Recognition runs offline. Install `requirements-voice.txt`, then press Download speech model once (about 40 MB, checksum-verified, kept in `models/`). Every command goes through the station's normal checks. Anything that moves the arm also needs motion allowed in the footer, and runs as soon as it is heard clearly; voice can lock motion but never allow it, and a phrase heard unclearly can only stop or end something. A voice "stop" is a software stop, not an E-stop.

## Development

Install developer/test tools with `python -m pip install -r requirements-dev.txt`. Run checks with:

```bash
pytest
ruff check .
```

Use only offline or mocked tests for robot code; never run a movement program as a test. Calibration files under `OpenCV/` and measurements under `programs/` are operational data and must be preserved.

### Dependencies

`requirements-kara-gui.txt` lists the GUI and runtime packages: PySide6 Essentials, headless OpenCV, NumPy, pyserial, pyusb, and the PAROL6 Python API (including its IK dependency). On macOS, install the `libusb` system library for USB exposure/focus controls (`brew install libusb`). Install `requirements-dev.txt` for pytest, pytest-qt, pytest-timeout, Ruff, and pre-commit. A physical camera and robot are optional for the desktop UI; use the simulator/mock-camera test fixtures for software checks.

## Workstation interface

The PySide6 workstation presents the processed camera in the center, with live settings beneath it, a collapsible console on the left, grouped category navigation on the right, and an always-available robot stop in the footer. The console starts collapsed to give the camera more room. Camera, motion, seek/pick, calibration, detection, workspace, and connection settings are organized by workflow; technical settings can be opened from their disclosure rows. Camera configuration, keyboard reference, and advanced detection/workspace details are collapsed until requested. The interface uses native Qt controls and a shared charcoal palette; settings scroll independently from the camera.

Navigation uses separate Workstation, Calibration, and Configuration headings. The compact console starts collapsed; both side panels can be toggled independently. Scrollbars and splitters use subtle native controls, and camera exposure/focus controls share a balanced responsive row. Advanced settings are disclosed in place without changing the control algorithms or safety interlocks.

Each sidebar has its own collapse control and retains a narrow reopen rail when collapsed. Settings use consistent group/row spacing and scroll independently of the live camera; advanced options stay in expandable sections.
