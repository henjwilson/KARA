"""Speech in and out for the voice assistant: the offline recognizer, the
microphone and spoken replies.

Recognition runs locally with Vosk, restricted to the assistant's own
phrases, so anything else is heard as unknown rather than guessed at. Vosk
and sounddevice are optional (requirements-voice.txt); without them, or
without the speech model, voice reports what is missing and the rest of
KARA is unaffected.
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import logging
import os
import queue
import shutil
import subprocess
import sys
import tempfile
import threading
import urllib.request
import zipfile
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path

log = logging.getLogger(__name__)

MODEL_NAME = "vosk-model-small-en-us-0.15"
MODEL_URL = f"https://alphacephei.com/vosk/models/{MODEL_NAME}.zip"
MODEL_SHA256 = "30f26242c4eb449f948e42cb302dd7a686cb29a3423a8367f99ff41780942498"
MODEL_MAX_BYTES = 300 * 1024 * 1024
INSTALL_HINT = "python -m pip install -r requirements-voice.txt"
UNKNOWN = "[unk]"
# A word heard with less confidence than this makes the phrase unclear.
MIN_CONFIDENCE = 0.6
BLOCK_FRAMES = 4000
LEAD_IN_S = 0.4


def missing_packages() -> str:
    """Why speech can't run in this Python, or empty if it can. Found without
    importing them: importing sounddevice starts the audio system."""
    missing = [name for name in ("vosk", "sounddevice") if importlib.util.find_spec(name) is None]
    if missing:
        return f"Voice needs vosk and sounddevice ({', '.join(missing)} missing): {INSTALL_HINT}"
    return ""


def model_ready(path: Path) -> bool:
    return (path / "am").is_dir() and (path / "conf").is_dir()


def install_model(path: Path) -> Path:
    """Download the speech model into ``path``, checked against its published
    SHA-256 before anything is extracted."""
    if model_ready(path):
        return path
    if path.name != MODEL_NAME:
        raise ValueError(f"The speech model folder must be named {MODEL_NAME}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="kara-speech-", dir=path.parent) as temp:
        temp_dir = Path(temp)
        archive = temp_dir / f"{MODEL_NAME}.zip"
        digest = hashlib.sha256()
        log.info("Downloading the speech model (about 40 MB) from %s", MODEL_URL)
        with urllib.request.urlopen(MODEL_URL, timeout=60) as response, archive.open("wb") as out:
            while chunk := response.read(256 * 1024):
                digest.update(chunk)
                out.write(chunk)
        if digest.hexdigest() != MODEL_SHA256:
            raise ValueError("The downloaded speech model failed its checksum; not installed.")
        with zipfile.ZipFile(archive) as bundle:
            total = 0
            for member in bundle.infolist():
                parts = Path(member.filename).parts
                if not parts or parts[0] != MODEL_NAME or ".." in parts or Path(
                        member.filename).is_absolute():
                    raise ValueError("Unexpected path in the speech model archive")
                total += member.file_size
                if total > MODEL_MAX_BYTES:
                    raise ValueError("The speech model archive is larger than expected")
            bundle.extractall(temp_dir)
        extracted = temp_dir / MODEL_NAME
        if not model_ready(extracted):
            raise ValueError("The speech model archive is missing its data")
        if path.exists():
            shutil.rmtree(path)
        extracted.replace(path)
    log.info("Speech model installed in %s", path)
    return path


def microphones() -> list[str]:
    """The names of the audio inputs on this machine."""
    try:
        import sounddevice as sd
        return [d["name"] for d in sd.query_devices() if d["max_input_channels"] > 0]
    except (ImportError, OSError) as exc:
        log.debug("No microphone list: %s", exc)
        return []


@dataclass(frozen=True)
class Heard:
    text: str
    # Words outside the phrases, or heard with low confidence: only a
    # command that stops something may act on it.
    unclear: bool


class Recognizer:
    """Turns 16-bit mono audio into the phrases it was given."""

    def __init__(self, model_path: Path, phrases: Iterable[str], rate: int) -> None:
        from vosk import KaldiRecognizer, Model, SetLogLevel
        SetLogLevel(-1)
        self._model = Model(str(model_path))
        self._rec = KaldiRecognizer(self._model, rate,
                                    json.dumps(sorted(set(phrases)) + [UNKNOWN]))
        self._rec.SetWords(True)
        self._lead_in = bytes(2 * int(rate * LEAD_IN_S))

    def lead_in(self) -> Heard | None:
        """Silence before the first word: the recognizer drops a word it hears
        right from the start, which a talk key that opens mid-breath causes."""
        return self.accept(self._lead_in)

    def accept(self, audio: bytes) -> Heard | None:
        """The phrase that just ended in ``audio``, if one did."""
        if not self._rec.AcceptWaveform(audio):
            return None
        return self._result(self._rec.Result())

    def finish(self) -> Heard | None:
        """Whatever was still being said when the audio ended."""
        return self._result(self._rec.FinalResult())

    def reset(self) -> None:
        self._rec.Reset()

    @staticmethod
    def _result(raw: str) -> Heard | None:
        result = json.loads(raw)
        words = result.get("result", [])
        known = [w for w in words if w.get("word") != UNKNOWN]
        if not known:
            return None
        unclear = len(known) != len(words) or any(
            w.get("conf", 0.0) < MIN_CONFIDENCE for w in known)
        return Heard(" ".join(w["word"] for w in known), unclear)


class Listener(threading.Thread):
    """Listens on one microphone and passes on each phrase heard.

    Only audio arriving while ``open()`` is true (push-to-talk held) is
    recognized; when it closes, everything said during that press is passed
    on as one phrase, and the recognizer starts afresh for the next press.
    """

    def __init__(self, model_path: Path, phrases: list[str], microphone: str,
                 heard: Callable[[Heard], None], open: Callable[[], bool],
                 ready: Callable[[str], None], failed: Callable[[str], None]) -> None:
        super().__init__(name="voice-listener", daemon=True)
        self.model_path, self.phrases, self.microphone = model_path, phrases, microphone
        self.heard, self.open, self.ready, self.failed = heard, open, ready, failed
        self.closing = threading.Event()

    def run(self) -> None:
        missing = missing_packages()
        if missing:
            self.failed(missing)
            return
        if not model_ready(self.model_path):
            self.failed("The speech model isn't installed: press Download speech model.")
            return
        try:
            import sounddevice as sd
        except OSError as exc:
            self.failed(f"The audio library could not load: {exc}")
            return
        try:
            device = self._device(sd)
            info = sd.query_devices(device, "input")
            rate = int(info["default_samplerate"])
            recognizer = Recognizer(self.model_path, self.phrases, rate)
            samples: queue.Queue[bytes] = queue.Queue(maxsize=20)

            def on_audio(data, _frames, _time, _status) -> None:
                try:
                    samples.put_nowait(bytes(data))
                except queue.Full:
                    log.debug("Voice audio dropped: the recognizer is behind")

            with sd.RawInputStream(samplerate=rate, blocksize=BLOCK_FRAMES, device=device,
                                   dtype="int16", channels=1, callback=on_audio):
                self.ready(info["name"])
                self._listen(recognizer, samples)
        except (sd.PortAudioError, ValueError, OSError, RuntimeError) as exc:
            self.failed(f"Microphone error: {exc}")

    def _device(self, sd) -> int | None:
        if not self.microphone:
            return None
        for index, info in enumerate(sd.query_devices()):
            if info["name"] == self.microphone and info["max_input_channels"] > 0:
                return index
        raise ValueError(f"microphone '{self.microphone}' is not connected")

    def _listen(self, recognizer: Recognizer, samples: queue.Queue[bytes]) -> None:
        was_open = False
        pieces: list[Heard] = []
        while not self.closing.is_set():
            try:
                audio = samples.get(timeout=0.2)
            except queue.Empty:
                audio = None
            if self.open():
                if not was_open:
                    was_open = True
                    pieces = []
                    piece = recognizer.lead_in()
                else:
                    piece = None
                if audio is not None:
                    piece = recognizer.accept(audio)
                if piece is not None:
                    pieces.append(piece)
            elif was_open:
                was_open = False
                final = recognizer.finish()
                recognizer.reset()
                heard = combine([*pieces, *([final] if final is not None else [])])
                if heard is not None:
                    self.heard(heard)


def combine(pieces: list[Heard]) -> Heard | None:
    """One press of the talk key is one command, however many pauses the
    recognizer split it at."""
    if not pieces:
        return None
    return Heard(" ".join(p.text for p in pieces), any(p.unclear for p in pieces))


def speak_command(text: str) -> tuple[list[str], dict[str, str]] | None:
    """The system's own text-to-speech command for ``text``, never through a shell."""
    if sys.platform == "darwin":
        return ["say", text], {}
    if os.name == "nt":
        # The text travels in the environment, so no quoting can change the script.
        script = ("Add-Type -AssemblyName System.Speech; "
                  "(New-Object System.Speech.Synthesis.SpeechSynthesizer).Speak($env:KARA_SAY)")
        return ["powershell", "-NoProfile", "-Command", script], {"KARA_SAY": text}
    if shutil.which("espeak"):
        return ["espeak", text], {}
    return None


class Speaker:
    """Says replies one at a time; a new reply cuts off the last."""

    def __init__(self) -> None:
        self._process: subprocess.Popen | None = None
        self._lock = threading.Lock()

    @property
    def available(self) -> bool:
        return speak_command("") is not None

    def say(self, text: str) -> None:
        command = speak_command(text)
        if command is None:
            return
        argv, extra = command
        with self._lock:
            self._cut_off()
            try:
                self._process = subprocess.Popen(
                    argv, env={**os.environ, **extra}, stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError as exc:
                log.warning("Spoken reply failed: %s", exc)

    def speaking(self) -> bool:
        with self._lock:
            if self._process is None:
                return False
            if self._process.poll() is None:
                return True
            self._process = None
            return False

    def stop(self) -> None:
        with self._lock:
            self._cut_off()

    def _cut_off(self) -> None:
        if self._process is not None and self._process.poll() is None:
            self._process.kill()
            self._process.wait(timeout=1)
        self._process = None


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    from core.settings import DataPaths
    install_model(DataPaths().speech_model)
