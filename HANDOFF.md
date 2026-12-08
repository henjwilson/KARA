# KARA handoff for Claude Code

## Repository state

- Branch `gui/visual-redesign`, HEAD `608f4de` (`Verified functional baseline before UI redesign`). The working tree has a large uncommitted GUI/core refactor and calibration/data changes; preserve them. No staged changes were reported. Do not reset or clean the tree.
- Current uncommitted work spans `gui/`, `core/`, `OpenCV/`, tests, docs, `programs/cartesian_coords.csv`, and untracked `core/drop_profiles.py`, `programs/drop_profiles/`, `programs/calibration_backups/`, assets, and snapshot files. See `git status --short` for the complete live list.
- Never move the physical robot during development. Keep calibration files and raw captures intact. Do not push.

## Implemented: top-center-centric Seek

- The measured center of the segmented top face is now the primary camera observation (`raw_top_xy`), rather than a cube-model projection. The projected/model top center (`top_xy`) remains available as a separate estimate.
- Seek tracking and drop measurement use raw top-center pixels and map those through the table calibration into robot XY. Stable tracking carries the raw center; overlays use the same observation, so displayed points should represent the sampled top face rather than the projected cube center.
- Measurements can retain the observed top-face box/outline, fitted cube box and fit error, map coordinates, yaw, level/height, crop bounds, and per-frame raw observations. Drop rows store median top pixels, samples, and a calibration snapshot; JPEG crops are stored under the active profile's `drop_observations/<id>/` directory.
- `core/drop_calibration.py::_json_safe` converts NumPy arrays/scalars recursively before JSON serialization. This fixes the observed `ndarray is not JSON serializable` failure.
- Existing correction fitting and Seek correction remain enabled. Historical data lacking raw pixels still uses the legacy estimate/reprojection path; it is not magically converted into raw measurements.

## V2 historical reconstruction: method and findings

- V2 history lives in `programs/drop_profiles/V2/drops.csv` and `programs/drop_profiles/V2/drop_sets.json`; the legacy coordinate source is `programs/cartesian_coords.csv`. The two V2 sets contain 155 archived pairs total (102 + 53). These historical CSVs have the original 9-column schema and no stored camera pixels/samples/snapshots.
- Read-only reverse engineering fitted the existing correction model from archived camera/robot pairs using leave-one-out evaluation (thin-plate correction, with heading/height terms handled by `OpenCV/placement.py`). Result: V2 155 pairs, about 2.9 mm LOO error; Default 109 pairs, about 2.6 mm. These are model-fit estimates from legacy reconstructed camera coordinates—not independently verified raw-pixel accuracy.
- The 2026-12-08 camera snapshot (`kara-20261208-012408.png`, 1920x1080) was analyzed offline: 44 candidate blocks, 43 usable top fits. Global matching to archived V2 points was ambiguous/poor (median 17.6 mm; only 9/43 under 10 mm and 16/43 under 15 mm). Some near matches map to multiple historical heading records at one site. Without identity labels tying visible blocks to old drops, the image cannot reliably recover historical point identity or raw top centers.
- `programs/calibration_backups/2026-12-08-before-data-integrity-fixes/` is the checkpoint matching the current calibration/coordinate/V2 archive at its creation. The earlier `before-raw-pixel-mapping` checkpoint is stale (it lacks the later 53-pair V2 set). Compare hashes/content before any migration or write-path change.

## Current data formats and important code

- `OpenCV/table_calibration.json`: current table homography/plane/markers plus embedded portable drop archive (`drop_sets`). `OpenCV/table_calibration.before_touch.json` is also valuable historical data.
- CSV rows pair robot release pose (`x_mm...rz_deg`, `level`) with camera evidence. New schema adds `top_px_x`, `top_px_y`, `fit_error_px`, `sample_count`, `raw_samples_json`, and `calibration_snapshot_json`. Old V2 and cartesian rows remain 9-column legacy records.
- Current counts: `cartesian_coords.csv` 224 rows/109 adjacent pairs, no raw pixels; V2 `drops.csv` 310 rows/155 pairs, no raw pixels; V3 `drops.csv` 6 rows/3 adjacent pairs, all three camera rows have raw pixels, 30 samples, and snapshots. V3 has three robot/camera pair entries. Do not overwrite or migrate these in place without a verified backup.
- Key flow: `OpenCV/util.py::_find_top_face` finds the face and `detect_colored_blocks` records its raw centroid; `OpenCV/cube_pose.py::fit_cube` and `_apply_pose` retain the separate model fit; `OpenCV/table_map.py::BlockTracker.update` stabilizes observations; `core/vision.py::Vision._track_blocks` and `_measure` produce Seek/measurement data.
- Persistence/profile path: `core/drop_profiles.py::DropProfiles`; `core/drop_calibration.py::DropCalibration` and `_json_safe`; `core/calibration.py::append_rows`; `OpenCV/drop_pairs.py::current_pairs`, `carried_pairs`, `_pixel_in_current_view`; correction fitting in `OpenCV/placement.py::DropCorrection`, `load_drop_correction`, `plan_seek_pick`.

## Completed fixes, limits, and failed approaches

- Completed in the current uncommitted work: named profile plumbing and profile-aware calibration/correction loading; atomic CSV/calibration writes; preservation/reprojection of measured pixels across camera views; raw evidence and snapshots on new measurements; green-area-only three-heading drop plans; drop workflow advances to the next point without re-picking the released block; startup initialization order fix for saved points; NumPy-safe JSON serialization.
- Historical nearest-neighbor/global assignment of unlabeled blocks to V2 points was tested and rejected as unreliable. Do not treat it as a recovered mapping. The old projected cube center is retained only as a distinct model estimate, not the new primary measurement.
- Current V3 rows show successful persistence after the serialization fix, but no complete fresh V3 calibration or comparative Seek accuracy evaluation is recorded.
- No confirmed current hardware-link diagnosis is available from this handoff. Physical camera/arm behavior remains to be checked by the user with normal machine safeguards.

## Top-center reconstruction of historical pairs (Claude Code, 2026-12-08)

- Legacy camera rows store `map_xy(contact_xy)`: the table point under the top face. Projecting it at `(level+1)*15 mm` through the camera of its own calibration (`drop_pairs.reconstructed_pixel`) gives the top-face pixel; on `kara-20261208-012408.png` this lands 0.744 mm mean / 1.80 mm max from the segmented top face (43 blocks; `tests/test_top_center.py`).
- Archived pair sets now keep their calibration's camera (`calibration_snapshot`, written by `archive_pairs`). V2's two sets were given theirs, matched exactly by marker spots: 102 pairs <- 2026-12-08T03:53:15Z, 53 <- 06:35:01Z. Only that key was added; originals and the historical calibrations are in `programs/calibration_backups/2026-12-08-before-top-center-reconstruction/`.
- The correction reports each pair's top-face pixel as measured, reconstructed (own camera, carried into today's view by `_pixel_in_current_view`, no marker-similarity shift on top) or estimated (today's camera; sets without a snapshot, e.g. Default's older one). V2: 0 / 155 / 0. Reconstructed pixels differ from the previous estimates by 0.07 mm mean, so V2's 2.9 mm leave-one-out error is unchanged.
- New drop measurements log world XY as `on_plane(raw top pixel, (level+1)*side)`, so they reproject exactly onto their stored pixel. Hand-logged Y rows (table Refine) still use `contact_xy`.

## Latest verification and next steps

- Latest recorded targeted checks after the JSON fix: `.venv/bin/python -m py_compile core/drop_calibration.py`, `.venv/bin/ruff check core/drop_calibration.py`, and `git diff --check -- core/drop_calibration.py` passed. A read-only NumPy-to-JSON serialization check passed. Earlier broad module compile/Ruff checks passed. No fresh full test-suite run is recorded for the latest changes; older full-suite result (before this data-integrity work) was 19 passed. No physical robot motion was run by the assistant.
- Next: inspect `git status` and diffs before edits; confirm active profile/paths and the three V3 pairs load correctly offline; add tests around raw-vs-projected top centers, profile switching, and crash-safe paired CSV persistence using mocks; run Ruff and safe mocked tests. Then gather more labeled V3 raw measurements and compare correction/Seek predictions against measured outcomes before relying on them. Keep V2 unchanged as the historical baseline.
