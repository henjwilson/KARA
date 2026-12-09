"""Voice: spoken commands for the station, and spoken answers.

Everything heard becomes a call to the station's own methods, so voice goes
through the same interlocks as the keys and buttons. Anything that moves the
arm also needs motion allowed in the footer (voice can lock motion but never
allow it) and a spoken "confirm ..." naming the same command, checked again
against the station's state when it arrives. A phrase heard unclearly can
only stop or end something. Voice is not a safety system: STOP and the
hardware E-stop are.
"""

from __future__ import annotations

import logging
import queue
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from pathlib import Path

from core.drop_calibration import Phase
from core.settings import BLOCK_COLORS, VoiceSettings
from core.speech import (
    Heard,
    Listener,
    Speaker,
    install_model,
    microphones,
    missing_packages,
    model_ready,
)

log = logging.getLogger(__name__)

CONFIRM = "confirm "
LIST_MICROPHONES = Heard("", unclear=False)


@dataclass(frozen=True)
class Command:
    name: str
    phrases: tuple[str, ...]
    # Stops or ends something: runs at once, even if heard unclearly.
    safe: bool = False
    # Moves the arm: needs motion allowed and a spoken confirm.
    motion: bool = False
    # Needs a spoken confirm though it doesn't move the arm.
    confirm: bool = False
    hint: str = ""


COMMANDS: tuple[Command, ...] = (
    Command("stop", ("stop", "stop robot", "halt"), safe=True,
            hint="software stop: halts the arm and ends every workflow"),
    Command("end", ("end seek", "end workflow", "finish"), safe=True,
            hint="end the running workflow gracefully"),
    Command("lock", ("lock motion",), safe=True),
    Command("cancel", ("cancel", "never mind"), safe=True, hint="drop a move awaiting confirm"),
    Command("status", ("status", "what are you doing")),
    Command("blocks", ("what do you see", "how many blocks")),
    Command("pose", ("where are you", "read pose")),
    Command("repeat", ("repeat", "say again")),
    Command("help", ("help", "what can i say")),
    Command("snapshot", ("take a snapshot", "snapshot")),
    Command("show_reach", ("show reach",)),
    Command("hide_reach", ("hide reach",)),
    Command("connect", ("connect",)),
    Command("unlock", ("allow motion", "unlock motion"),
            hint="refused: motion is allowed only in the footer"),
    Command("calibrate_table", ("calibrate table", "calibrate the table"), confirm=True),
    Command("home", ("go home", "home"), motion=True),
    Command("calibrated_home", ("calibrated home",), motion=True,
            hint="every joint seeks its limit switch"),
    Command("open", ("open gripper", "open the gripper"), motion=True),
    Command("close", ("close gripper", "close the gripper"), motion=True),
    Command("seek", ("start seek", "seek", "pick up the blocks"), motion=True,
            hint="the colors chosen under Seek/Pick; no confirm in dry run"),
    *(Command(f"seek_{color}", (f"seek {color}", f"pick up {color}",
                                f"pick up the {color} blocks"), motion=True,
              hint=f"seek {color} blocks only")
      for color in BLOCK_COLORS),
)
BY_PHRASE = {phrase: command for command in COMMANDS for phrase in command.phrases}


def normalize(text: str) -> str:
    return " ".join("".join(c if c.isalnum() else " " for c in text.lower()).split())


def phrases() -> list[str]:
    """Every phrase the recognizer may hear."""
    spoken = list(BY_PHRASE)
    spoken += [CONFIRM + p for c in COMMANDS if c.motion or c.confirm for p in c.phrases]
    return spoken


def phrasebook() -> list[tuple[str, str]]:
    """(what to say, what it does) for each command, for the Voice page."""
    rows = []
    for command in COMMANDS:
        note = command.hint
        if command.motion or command.confirm:
            note = "; ".join(filter(None, [f'then "confirm {command.phrases[0]}"', note]))
        rows.append((" / ".join(command.phrases), note))
    return rows


@dataclass
class Pending:
    command: Command
    phrase: str
    until: float


class Assistant:
    """Turns phrases into station commands and answers in a short sentence."""

    def __init__(self, station, settings: VoiceSettings,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.station = station
        self.settings = settings
        self.clock = clock
        self.last_reply = ""
        self._pending: Pending | None = None
        # Re-entrant: the stop command calls station.stop, which cancels here.
        self._lock = threading.RLock()

    def handle(self, text: str, unclear: bool = False) -> str:
        phrase = normalize(text)
        if not phrase:
            return ""
        confirming = phrase.startswith(CONFIRM)
        command = BY_PHRASE.get(phrase.removeprefix(CONFIRM) if confirming else phrase)
        if confirming and command is not None and not (command.motion or command.confirm):
            command = None
        with self._lock:
            reply = self._handle(command, phrase, confirming, unclear)
            if command is None or command.name != "repeat":
                self.last_reply = reply
            return reply

    def _handle(self, command: Command | None, phrase: str, confirming: bool,
                unclear: bool) -> str:
        pending = self._live_pending()
        if command is None:
            return "Sorry, I don't know that one. Say help for what I can do."
        if unclear and not command.safe:
            if confirming and pending is not None:
                return f"I didn't catch that clearly. Say confirm {pending.phrase} again."
            return "I didn't catch that clearly; please say it again."
        if command.safe:
            return self._run(command)
        if confirming:
            if pending is None:
                return "Nothing is waiting to be confirmed."
            self._pending = None
            if pending.command is not command:
                return f"That didn't match, so I cancelled {pending.phrase}."
            return self._refusal(command) or self._run(command)
        refusal = self._refusal(command)
        if refusal:
            return refusal
        if self._needs_confirm(command):
            self._pending = Pending(command, command.phrases[0],
                                    self.clock() + self.settings.confirm_s)
            return f"Say confirm {command.phrases[0]}."
        return self._run(command)

    def _live_pending(self) -> Pending | None:
        if self._pending is not None and self.clock() > self._pending.until:
            self._pending = None
        return self._pending

    def _needs_confirm(self, command: Command) -> bool:
        if command.name.startswith("seek") and self.station.settings.seek.dry_run:
            return False
        return command.motion or command.confirm

    def cancel(self) -> str:
        """Forget a command awaiting confirm; what was forgotten."""
        with self._lock:
            pending, self._pending = self._live_pending(), None
            return pending.phrase if pending else ""

    def restart_window(self) -> None:
        """The confirm prompt has just been said: the time to answer starts now."""
        with self._lock:
            if self._live_pending() is not None:
                self._pending.until = self.clock() + self.settings.confirm_s

    def prompt(self) -> str:
        with self._lock:
            pending = self._live_pending()
            if pending is None:
                return ""
            left = max(0.0, pending.until - self.clock())
            return f'VOICE: say "confirm {pending.phrase}" ({left:.0f} s)'

    # -- What each command needs ----------------------------------------------------------

    def _refusal(self, command: Command) -> str:
        """Why ``command`` can't run now, from the station's current state."""
        state = self.station.state()
        seek = command.name.startswith("seek")
        moves = command.motion and not (seek and self.station.settings.seek.dry_run)
        if moves:
            if not state.connected:
                return "The robot isn't connected."
            if not state.robot.responding:
                return "The robot isn't responding."
            if state.robot.estop_pressed:
                return "The E-stop is pressed."
            if not state.motion_enabled:
                return "Motion is locked. Allow it in the footer first."
        if not (command.motion or command.confirm):
            return ""
        if state.stopping:
            return "The arm is still stopping."
        if state.seeking:
            return "Seek is already running." if seek else "Seek is running. Say end seek first."
        if state.table_calibrating or state.drop.phase not in (
                Phase.IDLE, Phase.DONE, Phase.CANCELLED, Phase.FAILED):
            return "Finish calibrating first."
        if state.busy:
            return f"The arm is busy: {state.job}."
        if (seek or command.name == "calibrate_table") and state.camera.state != "running":
            return "The camera isn't running."
        if seek and not state.vision.correction_ok:
            return "Seek needs the table calibration and drop pairs first."
        return ""

    def _run(self, command: Command) -> str:
        station = self.station
        name = command.name
        if name == "stop":
            station.stop()
            return "Stopped. This is a software stop, not an emergency stop."
        if name == "end":
            ended = station.end_workflow()
            return f"{ended}." if ended else "Nothing is running."
        if name == "lock":
            station.set_motion_enabled(False)
            return "Motion locked."
        if name == "cancel":
            cancelled = self.cancel()
            return f"Cancelled {cancelled}." if cancelled else "Nothing to cancel."
        if name == "unlock":
            return "For safety, motion can only be allowed with the button in the footer."
        if name == "help":
            return ("Ask what do you see, status, or where are you. Say go home, open gripper, "
                    "or seek yellow, then confirm. Say stop at any time.")
        if name == "repeat":
            return self.last_reply or "I haven't said anything yet."
        if name == "status":
            return self._status()
        if name == "blocks":
            return self._blocks()
        if name == "pose":
            pose = station.state().robot.pose
            if pose is None:
                return "I don't know where the arm is; it isn't connected."
            return f"The tool is at X {pose[0]:.0f}, Y {pose[1]:.0f}, Z {pose[2]:.0f} millimetres."
        if name == "snapshot":
            return "Snapshot saved." if station.snapshot() else "There's no camera frame to save."
        if name in ("show_reach", "hide_reach"):
            station.set_setting("vision.show_reach", name == "show_reach")
            return "Reach outline shown." if name == "show_reach" else "Reach outline hidden."
        if name == "connect":
            if station.state().connected:
                return "Already connected."
            station.connect()
            return "Connecting to the robot."
        if name == "calibrate_table":
            station.calibrate_table()
            return "Calibrating the table. Keep all four markers clear."
        if name in ("home", "calibrated_home"):
            station.home(calibrate_joints=name == "calibrated_home")
            return "Homing to the limit switches." if name == "calibrated_home" else "Homing."
        if name in ("open", "close"):
            station.gripper(close=name == "close")
            return f"{'Closing' if name == 'close' else 'Opening'} the gripper."
        if name.startswith("seek"):
            return self._seek(name.removeprefix("seek").removeprefix("_"))
        raise ValueError(f"voice command {name} has no action")

    def _seek(self, color: str) -> str:
        station = self.station
        if color:
            refused = station.set_setting("seek.colors", [color])
            if refused:
                return f"I couldn't choose {color}: {refused}"
        colors = " and ".join(station.settings.seek.colors) or "no"
        station.start_seek()
        if station.settings.seek.dry_run:
            return f"Dry run: looking for {colors} blocks. Nothing will move."
        return f"Seeking {colors} blocks."

    def _status(self) -> str:
        state = self.station.state()
        if not state.connected:
            parts = ["The robot isn't connected."]
        elif not state.robot.responding:
            parts = ["The robot isn't responding."]
        else:
            parts = ["Motion is allowed." if state.motion_enabled else "Motion is locked."]
        if state.seeking:
            parts.append(f"Seeking: {state.picked} picked, {state.failed_picks} failed.")
        elif state.table_calibrating:
            parts.append("Calibrating the table.")
        elif state.drop.phase not in (Phase.IDLE, Phase.DONE, Phase.CANCELLED, Phase.FAILED):
            parts.append(f"Drop calibration is {state.drop.phase.value}.")
        elif state.busy:
            parts.append(f"Busy: {state.job}.")
        else:
            parts.append("Nothing is running.")
        if state.camera.state != "running":
            parts.append(f"The camera is {state.camera.state}.")
        return " ".join(parts)

    def _blocks(self) -> str:
        state = self.station.state()
        if state.camera.state != "running":
            return "The camera isn't running."
        if not state.vision.calibration_ok:
            return "I can't place blocks without the table calibration."
        blocks = [b for b in state.vision.blocks if not b.done]
        if not blocks:
            return "I don't see any blocks."
        counts = {c: sum(b.color == c for b in blocks) for c in BLOCK_COLORS}
        listed = [f"{n} {c}" for c, n in counts.items() if n]
        if len(listed) > 1:
            listed = [", ".join(listed[:-1]) + " and " + listed[-1]]
        noun = "block" if len(blocks) == 1 else "blocks"
        stacked = sum(b.level > 0 for b in blocks)
        text = f"I see {len(blocks)} {noun}: {listed[0]}."
        if stacked:
            text += f" {stacked} {'is' if stacked == 1 else 'are'} stacked."
        return text


@dataclass(frozen=True)
class VoiceStatus:
    listening: bool = False
    state: str = "Off"
    microphone: str = ""
    heard: str = ""
    reply: str = ""
    error: str = ""
    prompt: str = ""
    model_ready: bool = False
    installing: bool = False
    missing: str = ""
    can_speak: bool = False
    microphones: tuple[str, ...] = field(default_factory=tuple)


class Voice:
    """The listener, the assistant and the speaker, on a thread of their own.

    Phrases are handled one at a time on the voice thread, so the GUI never
    waits on them.
    """

    def __init__(self, station, settings: VoiceSettings, model_path: Path) -> None:
        self.settings = settings
        self.model_path = model_path
        self.assistant = Assistant(station, settings)
        self.speaker = Speaker()
        self._inbox: queue.SimpleQueue[Heard] = queue.SimpleQueue()
        self._closing = threading.Event()
        self._thread = threading.Thread(target=self._run, name="voice", daemon=True)
        self._listener: Listener | None = None
        self._lock = threading.Lock()
        self._status = VoiceStatus(model_ready=model_ready(model_path),
                                   can_speak=self.speaker.available)
        self._spoke = False

    @property
    def status(self) -> VoiceStatus:
        with self._lock:
            status = self._status
        listening = self._listener is not None and self._listener.is_alive()
        state = status.state
        if listening and state == "Listening" and not self.speaker.quiet():
            state = "Speaking; the microphone is paused"
        return replace(status, listening=listening, state=state,
                       prompt=self.assistant.prompt())

    def _set(self, **changes) -> None:
        with self._lock:
            self._status = replace(self._status, **changes)

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._closing.set()
        self.stop_listening()
        self.speaker.stop()
        self._thread.join(timeout=2)

    def listen(self) -> None:
        if self._listener is not None and self._listener.is_alive():
            return
        self._set(state="Loading the speech model...", error="", microphone="")
        self._listener = Listener(
            self.model_path, phrases(), self.settings.microphone, heard=self.hear,
            muted=lambda: not self.speaker.quiet(), ready=self._ready, failed=self._failed)
        self._listener.start()

    def stop_listening(self) -> None:
        listener, self._listener = self._listener, None
        if listener is not None:
            listener.closing.set()
            listener.join(timeout=2)
            cancelled = self.assistant.cancel()
            if cancelled:
                log.info("Voice: stopped listening; %s is no longer awaiting confirm.",
                         cancelled)
        self._set(state="Off", microphone="")

    def hear(self, heard: Heard) -> None:
        """A phrase from the microphone, handled in turn on the voice thread."""
        self._inbox.put(heard)

    def list_microphones(self) -> None:
        """Find the microphones, on the voice thread. Asked for only when they're
        to be shown: the audio system starts the first time it is asked."""
        if not self.status.missing:
            self._inbox.put(LIST_MICROPHONES)

    def install_model(self) -> None:
        if self.status.installing:
            return
        self._set(installing=True, error="")

        def install() -> None:
            try:
                install_model(self.model_path)
            except (OSError, ValueError) as exc:
                log.error("The speech model could not be installed: %s", exc)
                self._set(error=f"Download failed: {exc}")
            finally:
                self._set(installing=False, model_ready=model_ready(self.model_path))
        threading.Thread(target=install, name="voice-model", daemon=True).start()

    def _ready(self, microphone: str) -> None:
        self._set(state="Listening", microphone=microphone)
        log.info('Voice is listening on %s. Say "help".', microphone)

    def _failed(self, error: str) -> None:
        self._set(state="Off", error=error)
        log.warning("Voice: %s", error)

    def _run(self) -> None:
        self._set(missing=missing_packages())
        while not self._closing.is_set():
            if self._spoke and self.speaker.quiet():
                self._spoke = False
                self.assistant.restart_window()
            try:
                heard = self._inbox.get(timeout=0.1)
            except queue.Empty:
                continue
            if heard is LIST_MICROPHONES:
                self._set(microphones=tuple(microphones()))
                continue
            try:
                reply = self.assistant.handle(heard.text, heard.unclear)
            except Exception:
                log.exception('Voice command "%s" failed', heard.text)
                reply = "Sorry, that failed. Check the console."
            unclear = " (unclear)" if heard.unclear else ""
            log.info('Voice heard "%s"%s: %s', heard.text, unclear, reply)
            self._set(heard=heard.text + unclear, reply=reply)
            if reply and self.settings.spoken_replies:
                self.speaker.say(reply)
                self._spoke = True
