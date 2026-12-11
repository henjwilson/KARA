"""Voice: spoken commands and answers, the microphone and the speech model."""

from __future__ import annotations

from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import QComboBox, QHBoxLayout

from core.speech import INSTALL_HINT
from core.state import StationState
from core.voice import TALK_KEY, phrasebook
from gui.tabs import (
    Page,
    SettingCheck,
    _Wheel,
    add_row,
    add_wide,
    button,
    label,
    set_note,
    set_text,
)

DEFAULT_MICROPHONE = "System default"
SAFETY = (f"The microphone is heard only while {TALK_KEY} is held; while voice is on, "
          f"{TALK_KEY} doesn't start drop calibration. Moves need motion allowed in the "
          "footer and run as soon as they are heard clearly; voice never allows motion. "
          "A voice stop is a software stop, not an emergency stop.")


class MicrophoneChoice(_Wheel, QComboBox):
    """The microphones voice found; the choice is the ``voice.microphone`` setting."""

    def __init__(self, station) -> None:
        super().__init__()
        self.station = station
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.setMinimumContentsLength(28)
        self.names: tuple[str, ...] = ()
        self.currentIndexChanged.connect(self._changed)

    def sync(self, names: tuple[str, ...]) -> None:
        chosen = self.station.store.get("voice.microphone")
        names = tuple(dict.fromkeys((*names, chosen) if chosen else names))
        with QSignalBlocker(self):
            if names != self.names:
                self.names = names
                self.clear()
                self.addItems([DEFAULT_MICROPHONE, *names])
            self.setCurrentIndex(names.index(chosen) + 1 if chosen else 0)

    def _changed(self, index: int) -> None:
        self.station.set_setting("voice.microphone", self.names[index - 1] if index else "")


class VoicePage(Page):
    title = "Voice"

    def __init__(self, station) -> None:
        super().__init__(station)
        grid = self.section("Voice")
        row = QHBoxLayout()
        self.start = button("Turn on voice", station.start_voice,
                            f"Then hold {TALK_KEY} while saying a phrase below; "
                            f"{TALK_KEY} also cuts off a spoken reply")
        self.stop = button("Turn off voice", station.stop_voice)
        self.download = button("Download speech model", station.install_speech_model,
                               "About 40 MB, once; recognition then runs offline")
        row.addWidget(self.start)
        row.addWidget(self.stop)
        row.addWidget(self.download)
        row.addStretch()
        add_wide(grid, row, 0)
        self.state = label(name="value")
        add_wide(grid, self.state)
        self.note = label(name="warning")
        add_wide(grid, self.note)
        self.heard = label(name="value")
        self.reply = label(name="value")
        add_row(grid, "Heard", self.heard)
        add_row(grid, "Reply", self.reply)
        self.spoken = self.bind(SettingCheck(station, "voice.spoken_replies", "Spoken replies"))
        add_wide(grid, self.spoken)

        grid = self.section("Setup", advanced=True)
        self.microphone = MicrophoneChoice(station)
        add_row(grid, "Microphone", self.microphone, tip="Used from the next Turn on voice")
        self.model = label(name="muted")
        add_wide(grid, self.model)

        grid = self.section("What you can say")
        add_wide(grid, label(f"Hold {TALK_KEY} and talk naturally: similar wording works, "
                             "and any color can be named.", "muted"), 0)
        for say, does in phrasebook():
            add_row(grid, say, label(does, "muted"))

        grid = self.section("More commands", advanced=True)
        add_wide(grid, label(SAFETY, "muted"), 0)
        for say, does in phrasebook(advanced=True):
            add_row(grid, say, label(does, "muted"))
        self.finish()

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        self.station.list_microphones()

    def show_state(self, state: StationState) -> None:
        voice = state.voice
        set_text(self.state, f"{voice.state}  ({voice.microphone})" if voice.microphone
                 else voice.state)
        if voice.missing:
            note = voice.missing
        elif voice.installing:
            note = "Downloading the speech model..."
        elif not voice.model_ready:
            note = "The speech model isn't installed yet: Download speech model."
        else:
            note = voice.error
        set_note(self.note, note)
        set_text(self.heard, voice.heard or "-")
        set_text(self.reply, voice.reply or "-")
        ready = voice.model_ready and not voice.missing
        self.start.setEnabled(ready and not voice.listening)
        self.stop.setEnabled(voice.listening)
        self.download.setVisible(not voice.model_ready and not voice.missing)
        self.download.setEnabled(not voice.installing)
        self.spoken.setEnabled(voice.can_speak)
        self.microphone.sync(voice.microphones)
        self.microphone.setEnabled(not voice.listening)
        set_text(self.model, ("Speech model installed: " + str(
            self.station.paths.speech_model)) if voice.model_ready else
            f"Speech packages: {INSTALL_HINT}" if voice.missing else
            "Speech model: not installed")
