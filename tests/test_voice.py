"""Voice, as a user meets it: phrases handed to the station's voice just as
the microphone listener hands them over, the station's interlocks behind
them, the parol6 simulator for the moves, and the offline recognizer on
synthesized speech. No microphone is opened and nothing is said aloud."""

from __future__ import annotations

import queue
import shutil
import subprocess
import sys
import threading
import wave

import pytest
from conftest import wait_for
from PySide6.QtCore import Qt

from core.speech import Heard, missing_packages, model_ready
from core.settings import DataPaths
from core.voice import phrases
from gui.navigation import CATEGORIES


@pytest.fixture
def say(window, station, qtbot, logs):
    """``say(text)`` hands ``text`` to voice as heard clearly and returns
    KARA's reply. Nothing is said aloud."""
    assert station.set_setting("voice.spoken_replies", False) == ""
    window.navigation.select("Voice")

    def handled(text: str) -> int:
        return sum(line.startswith(f'Voice heard "{text}"') for line in logs())

    def say(text: str) -> str:
        before = handled(text)
        station.voice.hear(Heard(text, unclear=False))
        wait_for(lambda: handled(text) > before, 5, qtbot, f'a reply to "{text}"')
        return station.voice.status.reply
    return say


def test_voice_answers_from_the_station_and_runs_what_needs_no_motion(
        say, window, vision_ready, data_paths, qtbot, logs):
    station = vision_ready
    page = window.pages[CATEGORIES.index("Voice")]

    assert say("what do you see") == (
        "I see 3 blocks: 2 yellow and 1 red.")
    wait_for(lambda: page.reply.text() == "I see 3 blocks: 2 yellow and 1 red.", 2, qtbot,
             "the Voice page to show the reply")
    assert 'Voice heard "what do you see"' in "\n".join(logs())
    assert say("status").startswith("The robot isn't connected.")
    assert "I don't know" in say("where are you")
    assert say("sing a song").startswith("Sorry")

    # The words matter, not the exact wording.
    assert station.set_setting("vision.show_labels", False) == ""
    assert say("show me what you see") == "I see 3 blocks: 2 yellow and 1 red."
    assert station.settings.vision.show_labels is True
    assert say("how many blocks are there") == "I see 3 blocks: 2 yellow and 1 red."
    assert say("how many yellow ones are there") == "I see 2 yellow blocks."
    assert say("how many red blocks") == "I see 1 red block."
    assert say("how many green blocks are there") == "I don't see any green blocks."
    assert say("where is the red block").startswith("The red block is ")
    assert say("where are the yellow ones").startswith("The nearest yellow block is ")
    assert say("how many have you picked") == "I haven't picked any blocks yet."
    assert say("who are you").startswith("I'm KARA")
    assert say("thank you") == "You're welcome. Happy to help."
    # A lone color or verb is not a command.
    assert say("blue").startswith("Sorry")
    assert say("open").startswith("Sorry")

    # Moves are refused without a robot, and voice can't allow motion.
    assert say("go home") == "The robot isn't connected."
    assert say("wave") == "The robot isn't connected."
    assert say("clean up the table") == "The robot isn't connected."
    assert "allowed with the button" in say("allow motion")
    assert not station.state().motion_enabled and not station.state().busy

    assert say("hide reach") == "Reach outline hidden."
    assert station.settings.vision.show_reach is False
    say("show reach")
    assert station.settings.vision.show_reach is True
    assert say("take a snapshot") == "Snapshot saved."
    assert len(list(data_paths.snapshots.glob("*.png"))) == 2
    assert say("repeat") == "Snapshot saved."

    # A dry-run seek moves nothing; it seeks only the color asked for, and
    # the footer's End workflow is voice's too.
    assert station.set_setting("seek.dry_run", True) == ""
    assert say("find the red ones") == (
        "Dry run: looking for red blocks. Nothing will move.")
    assert station.settings.seek.colors == ["red"]
    wait_for(lambda: station.state().seeking, 5, qtbot, "seek to start")
    wait_for(lambda: window.end.text() == "End seek", 2, qtbot, "the footer to offer End seek")
    wait_for(lambda: station.state().picked == 1, 30, qtbot, "the red block to be planned")
    assert say("end seek") == "End seek."
    wait_for(lambda: not station.state().seeking, 5, qtbot)
    assert say("end seek") == "Nothing is running."
    assert not station.worker.connected
    assert not window.voice.isVisible()


@pytest.mark.simulator
def test_voice_moves_at_once_but_only_when_allowed_and_heard_clearly(say, window, sim_station,
                                                                     qtbot, logs):
    station = sim_station

    assert say("go home") == (
        "Motion is locked. Allow it in the footer first.")
    assert not station.state().busy
    qtbot.mouseClick(window.motion, Qt.MouseButton.LeftButton)
    wait_for(lambda: station.state().motion_enabled, 2, qtbot)
    assert say("where are you").startswith("The tool is at X")

    # Heard unclearly, a move is refused and nothing runs.
    station.voice.hear(Heard("go home", unclear=True))
    wait_for(lambda: station.voice.status.heard == "go home (unclear)", 5, qtbot)
    assert station.voice.status.reply == "I didn't catch that clearly; please say it again."
    qtbot.wait(300)
    assert not station.state().busy and "Homing" not in "\n".join(logs())

    # Heard clearly, it runs straight away: no spoken confirm.
    homed = sum("Home complete." in line for line in logs())
    assert say("go home") == "Homing."
    wait_for(lambda: sum("Home complete." in line for line in logs()) > homed, 60, qtbot,
             "homing")
    wait_for(lambda: not station.state().busy, 5, qtbot)
    assert not station.state().mode.startswith("VOICE")

    # Locking is safe, so voice may do it; heard unclearly, stop still stops.
    assert say("lock motion") == "Motion locked."
    assert not station.state().motion_enabled
    assert say("status").startswith("Motion is locked.")
    stops = sum(line == "STOP." for line in logs())
    station.voice.hear(Heard("stop", unclear=True))
    wait_for(lambda: sum(line == "STOP." for line in logs()) > stops, 5, qtbot)


@pytest.mark.simulator
def test_voice_wave_homes_then_nods_the_wrist_and_stop_ends_it(say, window, sim_station,
                                                               qtbot, logs):
    station = sim_station
    qtbot.mouseClick(window.motion, Qt.MouseButton.LeftButton)
    wait_for(lambda: station.state().motion_enabled, 2, qtbot)

    assert say("say hello") == "Hello! Going home, then waving."
    wait_for(lambda: "Wave done." in logs(), 120, qtbot, "the wave")
    wait_for(lambda: not station.state().busy, 5, qtbot)
    # It ends where it started, at home with the wrist level.
    assert abs(station.worker.rbt.angles()[4]) < 1.0

    # STOP aborts a wave part way, like any other move.
    assert say("wave") == "Hello! Going home, then waving."
    wait_for(lambda: logs().count("Waving...") == 2, 60, qtbot, "the second wave to start")
    assert say("stop").startswith("Stopped.")
    wait_for(lambda: not station.state().busy, 10, qtbot, "the wave to stop")
    assert logs().count("Wave done.") == 1


def test_kara_stays_quiet_while_the_talk_key_is_held_and_drops_stale_replies(
        window, vision_ready, qtbot, logs, monkeypatch):
    """Holding the talk key must never be talked over: not by the reply to the
    phrase being said, and not by a reply to an earlier phrase that only
    finishes after the key went down again."""
    station = vision_ready
    voice = station.voice
    said: list[str] = []
    monkeypatch.setattr(voice.speaker, "say", said.append)
    assert station.set_setting("voice.spoken_replies", True) == ""

    def handled(text: str) -> int:
        return sum(line.startswith(f'Voice heard "{text}"') for line in logs())

    def hear(text: str) -> None:
        before = handled(text)
        voice.hear(Heard(text, unclear=False))
        wait_for(lambda: handled(text) > before, 5, qtbot, f'a reply to "{text}"')

    # A reply heard with the key up is spoken.
    hear("what do you see")
    assert said == ["I see 3 blocks: 2 yellow and 1 red."]

    # With the key held, nothing is said, though the command still runs and
    # its reply is shown.
    voice.talk(True)
    hear("hide reach")
    assert station.settings.vision.show_reach is False
    assert voice.status.reply == "Reach outline hidden."
    voice.talk(False)
    assert said == ["I see 3 blocks: 2 yellow and 1 red."]

    # A reply still being worked out when the key is pressed again is only
    # shown, even once the key is back up: the assistant's lock holds the
    # phrase past a whole new press.
    qtbot.wait(400)
    with voice.assistant._lock:
        voice.hear(Heard("show reach", unclear=False))
        qtbot.wait(100)
        voice.talk(True)
        voice.talk(False)
        qtbot.wait(400)
    wait_for(lambda: handled("show reach") == 1, 5, qtbot, "the stale phrase to be handled")
    assert station.settings.vision.show_reach is True
    assert voice.status.reply == "Reach outline shown."
    assert said == ["I see 3 blocks: 2 yellow and 1 red."]
    hear("status")
    assert len(said) == 2 and said[1].startswith("The robot isn't connected.")


def synthesize(text: str, path) -> bytes:
    subprocess.run(["say", "-o", str(path), "--data-format=LEI16@16000", text], check=True,
                   timeout=30)
    with wave.open(str(path), "rb") as audio:
        return audio.readframes(audio.getnframes())


@pytest.mark.skipif(sys.platform != "darwin" or shutil.which("say") is None,
                    reason="speech is synthesized with macOS say")
@pytest.mark.skipif(bool(missing_packages()) or not model_ready(DataPaths().speech_model),
                    reason="needs requirements-voice.txt and the speech model")
def test_the_recognizer_hears_only_kara_phrases(tmp_path):
    from core.speech import Recognizer, combine
    from core.voice import parse

    recognizer = Recognizer(DataPaths().speech_model, phrases(), 16000)

    def hear(text: str) -> Heard | None:
        """One press of the talk key, as the listener hears it: the audio
        starts with the first word, with no silence before it."""
        audio = synthesize(text, tmp_path / "speech.wav")
        pieces = [recognizer.lead_in()]
        for start in range(0, len(audio), 8000):
            pieces.append(recognizer.accept(audio[start:start + 8000]))
        pieces.append(recognizer.finish())
        recognizer.reset()
        return combine([p for p in pieces if p is not None])

    for phrase in ("what do you see", "how many red blocks are there", "go home",
                   "end seek", "seek the blue blocks", "pick up the yellow ones",
                   "clean up the table", "where is the blue block", "wave", "stop"):
        heard = hear(phrase)
        assert heard is not None and not heard.unclear, (phrase, heard)
        assert parse(heard.text) == parse(phrase), (phrase, heard)
    # Talk that isn't a command is at most unclear, so it can't start a move,
    # and a command buried in other words is unclear too.
    chatter = hear("the weather is lovely this afternoon")
    assert chatter is None or chatter.unclear, chatter
    buried = hear("please go home now")
    assert buried is not None and buried.unclear, buried


@pytest.mark.skipif(sys.platform != "darwin" or shutil.which("say") is None,
                    reason="speech is synthesized with macOS say")
@pytest.mark.skipif(bool(missing_packages()) or not model_ready(DataPaths().speech_model),
                    reason="needs requirements-voice.txt and the speech model")
def test_the_microphone_is_heard_only_while_the_talk_key_is_held(tmp_path, qtbot):
    from core.speech import Listener, Recognizer

    heard: list[Heard] = []
    held = threading.Event()
    listener = Listener(DataPaths().speech_model, phrases(), "", heard=heard.append,
                        open=held.is_set, ready=print, failed=print)
    recognizer = Recognizer(DataPaths().speech_model, phrases(), 16000)
    samples: queue.Queue[bytes] = queue.Queue()
    loop = threading.Thread(target=listener._listen, args=(recognizer, samples), daemon=True)
    loop.start()

    def speak(text: str) -> None:
        audio = synthesize(text, tmp_path / "speech.wav")
        for start in range(0, len(audio), 8000):
            samples.put(audio[start:start + 8000])
        wait_for(samples.empty, 10, qtbot, f'"{text}" to be taken from the microphone')
        qtbot.wait(500)

    try:
        speak("go home")
        assert heard == []
        # What is said while the key is held is passed on once it comes up,
        # even if the phrase hadn't ended in silence yet.
        held.set()
        speak("open gripper")
        held.clear()
        wait_for(lambda: heard, 5, qtbot, "the phrase to be passed on")
        assert heard == [Heard("open gripper", unclear=False)]
        speak("seek yellow")
        assert heard == [Heard("open gripper", unclear=False)]
    finally:
        listener.closing.set()
        loop.join(timeout=2)
