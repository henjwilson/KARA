# KARA GUI Refactor Handoff

## Original objectives

- Complete repository cleanup and modular refactor.
- Build a unified PySide6 GUI centered on Camera Station, with a small centered KARA logo, processed camera view centered, dynamic settings directly below it, collapsible console left, and collapsible category navigation right.
- Select camera settings by default.
- Preserve robot, vision, seeking, pickup, and calibration functionality.
- Remove obsolete programs and unnecessary dependencies.
- Make calibration data portable and persistent while preserving all 107 archived drop calibration pairs and raw measurements.
- Do not execute physical robot movements during testing.

## Architectural decisions observed

- `gui/main.py` is a thin window/controller; reusable layout, console, navigation and feature pages are split into `gui/layout.py`, `gui/console_panel.py`, `gui/navigation.py`, and `gui/tabs/`.
- Shared robot, camera, vision, seeking, calibration, jogging, and state logic is in `core/`.
- OpenCV table-map logic was extracted to `OpenCV/table_map.py`.
- Calibration persistence remains JSON/CSV based; verify paths and archived record count before changing it.

## Verified progress at handoff

- Git branch `camera_map`; HEAD `c7f6ed1 GUI_cleanup_backup`, tracking `origin/camera_map`.
- Large uncommitted cleanup/refactor exists. `git status` shows staged deletions of Waldo Commander files plus untracked `core/`, GUI modules, tests, and development requirements. Do not reset or revert these changes.
- GUI layout/page modules and `core` services exist. `gui/main.py` imports them.
- `OpenCV/table_map.py` was extracted and the corresponding `OpenCV/main.py` / `seek_yellow.py` changes should be reviewed for behavior parity.
- The prior Claude transcript (`~/.claude/projects/-Users-mishaalalali-KARA/febb311c-170b-4ec1-892f-d6497a0a4419.jsonl`) reports 18 tests passing, lint clean, and a headless launch check; these claims have not yet been independently re-run in this continuation.
- Prior session reported removing obsolete files after reference search. Confirm against git diff and `pyproject.toml` before accepting.

## Remaining work

- Recover full original requirements and final stopping point from the attached session excerpt and Claude JSONL transcript.
- Inspect all diffs, staged removals, and untracked files; validate imports and feature parity.
- Verify all 107 archived drop-calibration pairs and raw measurements remain intact and portable/persistent.
- Run appropriate non-motion tests and lint; never invoke robot action/program commands.
- Fix any identified regressions and update this handoff with exact results.

## Known risks / issues

- Working tree contains a broad destructive-looking staged deletion set, apparently repository cleanup; preserve it unless proven accidental and required files are missing.
- `OpenCV/table_calibration.json` and `OpenCV/table_calibration.before_touch.json` are important data and must not be overwritten/deleted during checks.
- Some launch pages can issue physical robot motion; test only safe/offscreen GUI paths and pure functions.
- Environment-specific Python/Qt and camera access may constrain GUI screenshot validation.

## Important locations

- GUI entrypoint: `launch_kara_gui.py`
- GUI: `gui/main.py`, `gui/layout.py`, `gui/navigation.py`, `gui/console_panel.py`, `gui/tabs/`
- Shared logic: `core/`
- Vision mapping: `OpenCV/table_map.py`, `OpenCV/table_fit.py`, `OpenCV/drop_pairs.py`
- Calibration data: `OpenCV/table_calibration.json`, `OpenCV/table_calibration.before_touch.json`, `OpenCV/drop_pairs.csv` (if present)
- Dependencies: `pyproject.toml`, `requirements-kara-gui.txt`, `requirements-dev.txt`

## Continuation verification (2026-12-07)

- Used the existing `.venv/bin/python` (Python 3.12); did not recreate it.
- Compared `OpenCV/table_calibration.json` with `git show c7f6ed1:OpenCV/table_calibration.json`: parsed JSON equality is `True`, including all metadata and raw values. It contains one archived set with four marker spots and exactly 107 pairs. Each pair retains camera XY, release XYZ, release RPY, and level (963 scalar measurements across the records). The comparison did not write to calibration files.
- Ran `.venv/bin/python -m pytest -q`: **19 passed** (114.56 s); this suite uses its fake-serial simulator and mock camera fixtures. No physical robot movement was run.
- Ran `.venv/bin/ruff check .`: **All checks passed**.
- Captured offscreen category screenshots using the project fixture; category navigation test passed. PNGs are in `/tmp/kara-gui-categories/` (Camera, Main, Seek/Pick, Calibrate, Cal. Drop, Detection, Workspace, Connection). Inspected Camera and Cal. Drop screenshots; Camera settings are below the processed-camera viewport, initial category is Camera, console/navigation are on left/right, and STOP remains visible. The no-camera state in the screenshot is the centered placeholder expected for offscreen/no-device context; category test used a mock camera.
- Current GUI page set maps Camera Station workflows across Camera, Main, Seek/Pick, Calibrate, Cal. Drop, Detection, Workspace and Connection. Original Camera Station behavior included live camera controls, exposure/focus, jogging, home/gripper/stop, table calibration, seek/pick, drop calibration, workspace/reach map, camera detections and coordinate logging; corresponding pages/services exist in `gui/tabs/` and `core/`. Exact physical-device parity remains hardware-dependent and must be verified safely on the robot.
- Dependencies documented in README and requirements files: GUI/runtime requirements in `requirements-kara-gui.txt`; test/lint additions in `requirements-dev.txt`. USB camera controls require system `libusb` as noted in requirements. This continuation did not perform a fresh isolated pip install because the user supplied a repaired, fully provisioned environment; installation reproducibility remains a separate check.
- No additional feature or layout regression was identified during screenshot review. Repository removals remain as pre-existing staged changes; no reset/revert was performed.
- Generated and inspected an eight-category offscreen contact sheet at `/tmp/kara-gui-categories/contact-sheet.png`; every page loaded and showed its own settings while retaining the shared camera, console, navigation and STOP layout.
