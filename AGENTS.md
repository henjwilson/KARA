# Repository guidance

- Preserve the user's existing uncommitted refactor and all calibration data.
- Never run physical robot movements during development or verification. Use offline, mocked, or offscreen checks only.
- Do not push changes to GitHub.
- Treat `OpenCV/table_calibration*.json`, `programs/drop_profiles/`, `programs/calibration_backups/`, drop-observation crops, drop-pair archives and raw coordinate measurements as valuable user data; compare before any migration and never overwrite or delete them in tests.
- Keep GUI presentation in `gui/` and shared robotics/vision logic in `core/`; preserve compatibility with existing entry points unless cleanup is verified.
- Run Ruff and the safe automated test suite after changes when dependencies are available.
- Test fixtures use fake serial, a private simulator port, and synthetic camera frames. They are the approved route for workflow verification.
- The portable calibration archive is embedded in `OpenCV/table_calibration.json`; always compare it with the original checkpoint before changing its schema or write path.
- New drop rows may include raw camera samples and a calibration snapshot. Preserve these with their paired robot release rows; make a verified backup before schema or write-path changes. Older V2 rows have no raw pixel metadata and must not be represented as measured raw centers.
- Runtime install: `python -m pip install -r requirements-kara-gui.txt`; development checks: `python -m pip install -r requirements-dev.txt`. macOS USB exposure/focus control also needs `libusb` (`brew install libusb`).
