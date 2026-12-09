# KARA voice integration bundle

This is a source extraction from KARA-voice-gui.zip, not a drop-in patch. Unpack into a separate staging folder and let Claude inspect and port it into the current KARA repository. Do not overwrite existing project files blindly.

- `voice/`: original offline recognizer CLI, parser, confirmation logic, legacy runner, model installer, dependencies and tests.
- `gui/voice_panel.py`, `gui/check.svg`: original PySide6 voice panel and its checkbox asset. The panel contains microphone selection, Vosk worker and OS-native spoken replies.
- `legacy_reference/programs/`: old launcher and robot-action code for reference only. The voice assistant and runner currently import the old launcher registry. Replace those dependencies with adapters to the current project's actual interfaces. Do not install these legacy robot scripts into the active project or launch them.

The old dashboard adapter expects `current_program_key`, `_busy`, `program_process`, `start_program`, `start_action` and `stop_robot`. The old GUI instantiated `VoicePanel(DashboardRunner(self), lambda: self.allow_motion.isChecked())`, connected `message` to its log and called `shutdown()` on close. These hooks are examples, not assumptions about the current repository. The old GUI test imports `KaraProgramsGUI` and needs adaptation. The CLI README describes the old architecture and must not be followed for real motion in the new project.

Port only what is needed. Discover useful voice interactions by inspecting the current repository and live application interfaces; do not build around the old hard-coded script list. Route through the current project's normal validated control paths, state and safety interlocks. Motion disabled by default, explicit matching confirmation for motion, fail closed on stale state or ambiguous recognition, no shell execution of recognized text, no second robot/camera controller, and no hardware operation during development/testing. Voice stop is not a physical emergency stop; never rely on recognition as a safety mechanism. Keep calibration data and existing functionality untouched. Test using mocks/offline mode.

Speech dependencies are listed in `voice/requirements.txt`. PySide6 is required for the original panel. The Vosk speech model is not bundled; the original setup script downloads it separately. No models, datasets, old GUI main, old robot backend, or calibration data are included.
