# CLAUDE.md - Project Guidelines for Claude Code

## Project Overview

KARA is a PySide6 desktop workstation for a PAROL6 arm and a fixed overhead
camera: live processed camera view, Cartesian jogging, seek-and-pick of colored
blocks, table and drop calibration, and the parol6 server connection, all in
one window. Start it with `python launch_kara_gui.py`.

## Layout

- `core/` — everything that isn't UI. `station.py` is the one controller the
  GUI talks to; it owns the camera session (`camera.py`), the robot worker
  (`robot.py`: one thread owns all motion and all IK), the vision pipeline
  (`vision.py`), seek (`seek.py`), table and drop calibration
  (`calibration.py`, `drop_calibration.py`), settings with validation and
  limits (`settings.py`) and the log buffer (`log.py`). `state.py` is the
  immutable snapshot the GUI reads. Voice (`voice.py`: phrases, the
  confirm-before-motion assistant; `speech.py`: Vosk, the microphone and
  spoken replies) only calls station methods, never the robot directly.
- `gui/` — the window (`layout.py`), camera view, console, navigation and one
  page per category in `gui/tabs/`. Pages read `station.state()` on a timer
  and call station methods; they hold no robot state.
- `OpenCV/` — the vision, calibration and pick-planning algorithms, imported
  as top-level modules (`core/__init__.py` puts the folder on `sys.path`).
  Treat these as proven code: don't rewrite them to make a change elsewhere.
- Data that must never be deleted: `OpenCV/table_calibration.json`,
  `OpenCV/table_calibration.before_touch.json`, `OpenCV/reach_map.npz`,
  `programs/cartesian_coords.csv`.
- Drop-calibration profiles (`core/drop_profiles.py`): `Default` is
  `cartesian_coords.csv` plus the pair sets stored in
  `table_calibration.json`; each named profile is a folder
  `programs/drop_profiles/<name>/` with `drops.csv` and `drop_sets.json`.
  The active profile alone decides what M M counts as tested and what seek's
  correction is fitted from. Hand-saved poses (C, Y) and Refine always use
  `cartesian_coords.csv`.

## Robot safety rules

- Nothing may move the arm at launch; motion stays locked until the user
  allows it.
- All motion goes through `RobotWorker.submit` / `run_motion`, so STOP can
  abort it. STOP and status use a second client, because the motion client
  holds its lock while a move is in flight.
- parol6's IK (`solve_ik`) isn't thread-safe: run every IK call on the robot
  worker thread.
- The software STOP is not an emergency stop; never label it as one.
- Voice never allows motion. A voice command that moves the arm needs
  motion already allowed and a matching spoken "confirm ...", re-checked
  against the station's state when it arrives. An unclear hearing may only
  stop or end something. Tests never open a microphone or speak aloud.
- Values that affect motion are validated against `LIMITS` in
  `core/settings.py` before they are used.

## Testing Guidelines

Tests use pytest-qt with the window offscreen (`QT_QPA_PLATFORM=offscreen`,
set in `tests/conftest.py`), a synthetic camera frame rendered from the saved
calibration (`tests/scene.py`), and the parol6 controller started in simulator
mode (`PAROL6_FAKE_SERIAL=1`). **No automated test may move real hardware.**

```bash
python -m pytest              # all tests
python -m pytest tests/test_layout.py -v
```

### Prefer Explicit Waits Over Fixed Sleeps

Wait for a condition (`qtbot.waitUntil(...)`, polling `station.state()`)
rather than sleeping. Fixed sleeps are only for debouncing simulated input
(~0.1 s) or when no condition can be checked.

### Testing Philosophy

**When tests fail, fix them.** Don't spend time deciding whether a failure is
"related to your changes"; the goal is a green run.

Prefer fewer, comprehensive tests that mimic manual use over many unit tests.
There are no coverage requirements: the goal is working features, not metrics.

- Drive the real window and station; unit-test only backend logic that needs
  isolating.
- **No tautological tests.** Assert behavior, not what's true by construction —
  not default fields, constructor args echoed back, enum literals,
  `isinstance`/frozen-raises. Drive a method or workflow and assert the outcome.
- A single test that exercises a complete workflow beats many shallow ones.
  Merge variations of the same thing into one test with several assertions.

### No testing theatre

- Default to real components (the simulator controller, the real station and
  window). A hand-rolled fake is a last resort.
- Never fake a contract you haven't read: match the real code's raise-vs-return
  behavior, return types and signatures.
- If a fake must mimic protocol behavior (acks, return codes, ordering,
  lifecycle), the test is at the wrong layer: use the real path.
- Enter through the real path (key events, button clicks, station methods),
  not internal helpers fed hand-built inputs.
- Derive cases from the requirement, not the code under test: "rejects invalid
  input" means NaN/inf/negative/zero, not the cases the code already handles.
- Assert outcomes, not interactions.
- A regression test must fail against the bug before the fix.
- Share expensive fixtures (the simulator server) at module or session scope.
- **Test results are in `test-results.xml` — ALWAYS read this file after
  running tests.** It has test names, durations, failure messages and full
  tracebacks. Do NOT re-run tests just to capture output you missed.
- **NEVER allow subagents to run tests.** Many tests are timing-sensitive and
  the machine doesn't have the resources for agents and tests at once. Only
  the main conversation runs tests, after all agents have completed.

## Common Tasks

### Adding a setting

1. Add the field, with its default, to the right dataclass in `core/settings.py`.
2. If it affects motion or can be out of range, add its bounds to `LIMITS`.
3. Show it on a page with `SettingInt` / `SettingFloat` / `SettingCheck` /
   `SettingChoice` from `gui/tabs/__init__.py`; they validate through the
   station and follow changes made elsewhere.

### Adding a UI element

1. Add it to the page in `gui/tabs/` (or `gui/layout.py` for the frame).
2. Give buttons `Qt.FocusPolicy.NoFocus` (use the `button()` helper) so the
   keyboard stays with the station.
3. Put labelled fields in with `add_row()`, and text or a row of buttons that
   has a line to itself with `add_wide()`: text in a narrower grid cell wraps
   long before the section's edge. A note that is often empty is set with
   `set_note()`, so it takes no room meanwhile.
4. **Verification requires a screenshot.** When a GUI change is presented for
   the user's approval, include a screenshot of the window with the relevant
   state populated (`window.grab().save(...)` works offscreen). Layout problems
   and dead space are invisible in code review.

## Code Style

- **Comments**: A comment may give a short WHY, but must NOT describe WHAT the
  code does. Describe the final implementation, not what changed.
- **Never ship declared-but-unimplemented API surface.** No "reserved" fields
  or params, no disabled placeholder buttons: implement it or leave it out.
- **Exception handling**: Never use `except Exception: pass`. Catch specific
  exceptions, or log the error meaningfully.
- Blocking work (robot commands, IK, file and USB I/O) never runs on the GUI
  thread.
- Lint with `ruff check .` (configured in `pyproject.toml`).
