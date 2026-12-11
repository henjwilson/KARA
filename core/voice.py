"""Voice: spoken commands for the station, and spoken answers.

Everything heard becomes a call to the station's own methods, so voice goes
through the same interlocks as the keys and buttons. Anything that moves the
arm also needs motion allowed in the footer (voice can lock motion but never
allow it), and runs as soon as it is heard clearly. A phrase heard unclearly
can only stop or end something. Voice is not a safety system: STOP and the
hardware E-stop are.
"""

from __future__ import annotations

import logging
import queue
import threading
import time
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

LIST_MICROPHONES = Heard("", unclear=False)
# The microphone stays open this long after the talk key is let go, so the
# end of a phrase said as the key comes up isn't cut off.
TAIL_S = 0.3
TALK_KEY = "M"
# Where a block counts as left or right of the arm, or near or far (mm).
SIDE_MM = 40.0
NEAR_MM = 200.0
FAR_MM = 300.0


@dataclass(frozen=True)
class Command:
    name: str
    # What the Voice page shows; similar wording works too.
    examples: tuple[str, ...]
    hint: str = ""
    # Stops or ends something: runs at once, even if heard unclearly.
    safe: bool = False
    # Moves the arm: needs motion allowed.
    motion: bool = False
    # Starts a workflow: refused while the arm or another workflow is busy.
    starts: bool = False
    # Listed under More commands on the Voice page.
    advanced: bool = False
    # Not listed at all: only there to answer when someone tries it.
    hidden: bool = False


COMMANDS: tuple[Command, ...] = (
    Command("stop", ("stop", "halt"), "software stop: halts the arm and ends every workflow",
            safe=True),
    Command("help", ("help", "what can I say")),
    Command("blocks", ("what do you see",), "names the blocks on the table"),
    Command("show", ("show me what you see",), "outlines the blocks and names them"),
    Command("count", ("how many blocks are there", "how many red blocks"),
            "counts all blocks or one color"),
    Command("where_block", ("where is the blue block",), "says where the nearest one is"),
    Command("seek", ("seek blue", "find the red blocks", "pick up the yellow ones"),
            "picks up blocks of the colors said, or the ones chosen under Seek/Pick",
            motion=True),
    Command("seek_all", ("clean up the table", "pick up everything"),
            "picks up blocks of every color", motion=True),
    Command("picked", ("how many have you picked",), "the score for this run"),
    Command("home", ("go home",), motion=True),
    Command("open", ("open the gripper", "let go"), motion=True),
    Command("close", ("close the gripper", "grab it"), motion=True),
    Command("wave", ("wave", "say hello"), "goes home, then nods the wrist twice",
            motion=True),
    Command("status", ("status", "what are you doing")),
    Command("intro", ("who are you", "introduce yourself")),
    Command("thanks", ("thank you", "good job")),
    Command("end", ("end seek", "finish"), "end the running workflow gracefully", safe=True,
            advanced=True),
    Command("lock", ("lock motion",), safe=True, advanced=True),
    Command("pose", ("where are you",), "reads the tool position", advanced=True),
    Command("repeat", ("repeat", "say that again"), advanced=True),
    Command("snapshot", ("take a snapshot", "take a picture"), advanced=True),
    Command("show_reach", ("show reach",), advanced=True),
    Command("hide_reach", ("hide reach",), advanced=True),
    Command("connect", ("connect",), advanced=True),
    Command("calibrate_table", ("calibrate the table",), starts=True, advanced=True),
    Command("calibrated_home", ("calibrated home",), "every joint seeks its limit switch",
            motion=True, advanced=True),
    Command("unlock", ("allow motion",), hidden=True),
)
BY_NAME = {command.name: command for command in COMMANDS}

GRIPPER_WORDS = ("gripper", "hand", "claw")
SEEK_WORDS = ("seek", "find", "pick", "grab", "get", "collect", "clean")
THANKS = ("thank", "thanks", "good job", "nice job", "great job", "well done")
# Words the recognizer listens for besides the colors; anything else is
# unknown, which makes the phrase unclear. "and" is left out: it is heard in
# place of "end", which would turn "end seek" into a seek.
VOCABULARY = (
    "stop", "halt", "freeze", "end", "finish", "lock", "unlock", "allow", "motion", "help",
    "repeat", "again", "who", "are", "you", "introduce", "yourself", "your", "name",
    "thank", "thanks", "good", "nice", "great", "job", "well", "done", "wave", "say",
    "hello", "how", "many", "picked", "pick", "where", "is", "block", "blocks", "ones",
    "one", "show", "me", "what", "do", "see", "can", "status", "doing", "snapshot",
    "picture", "photo", "take", "reach", "hide", "connect", "calibrate", "calibrated",
    "table", "home", "go", "open", "close", "gripper", "hand", "claw", "let", "release",
    "grab", "grip", "it", "seek", "find", "get", "collect", "clean", "up", "all",
    "everything", "the", "a", "there", "i", "have", "that", "start", "seeking",
)


@dataclass(frozen=True)
class Intent:
    command: Command
    # The colors named, in BLOCK_COLORS order; empty if none were.
    colors: tuple[str, ...] = ()


def normalize(text: str) -> str:
    return " ".join("".join(c if c.isalnum() else " " for c in text.lower()).split())


def phrases() -> list[str]:
    """Every word the recognizer may hear: words, not whole phrases, so any
    wording made of them reaches ``parse``."""
    words = set(VOCABULARY)
    for color in BLOCK_COLORS:
        words.update((color, color + "s"))
    return sorted(words)


def parse(text: str) -> Intent | None:
    """The command ``text`` asks for, from its key words rather than its exact
    wording, or None. A move needs both an action and what it acts on, so a
    stray word can't start one."""
    words = normalize(text).split()
    if not words:
        return None
    padded = f" {' '.join(words)} "

    def has(*keys: str) -> bool:
        return any(f" {key} " in padded for key in keys)

    colors = tuple(c for c in BLOCK_COLORS if c in words or c + "s" in words)

    def intent(name: str, named: tuple[str, ...] = ()) -> Intent:
        return Intent(BY_NAME[name], named)

    if has("stop", "halt", "freeze"):
        return intent("stop")
    if has("end", "finish"):
        return intent("end")
    if has("unlock", "allow"):
        return intent("unlock")
    if has("lock"):
        return intent("lock")
    if has("help", "what can i say"):
        return intent("help")
    if has("repeat", "again"):
        return intent("repeat")
    if has("who are you", "introduce", "your name"):
        return intent("intro")
    if has(*THANKS):
        return intent("thanks")
    if has("wave", "say hello"):
        return intent("wave")
    if has("how many"):
        return intent("picked") if has("picked") else intent("count", colors)
    if has("where"):
        if colors or has("block", "blocks", "one", "ones"):
            return intent("where_block", colors)
        return intent("pose") if has("you") else None
    if has("reach"):
        return intent("hide_reach") if has("hide") else intent("show_reach")
    if has("show me", "show what"):
        return intent("show")
    if has("see"):
        return intent("blocks")
    if has("status", "what are you doing"):
        return intent("status")
    if has("snapshot", "picture", "photo"):
        return intent("snapshot")
    if has("connect"):
        return intent("connect")
    if has("calibrate", "calibrated"):
        if has("table"):
            return intent("calibrate_table")
        return intent("calibrated_home") if has("home") else None
    if has("home"):
        return intent("home")
    if has("let go", "release") or (has("open") and has(*GRIPPER_WORDS)):
        return intent("open")
    if has("grab it", "grip it") or (has("close") and has(*GRIPPER_WORDS)):
        return intent("close")
    if has(*SEEK_WORDS):
        if has("everything", "all") or (has("clean") and not colors):
            return intent("seek_all")
        if colors or has("seek", "block", "blocks", "ones"):
            return intent("seek", colors)
    return None


def phrasebook(advanced: bool = False) -> list[tuple[str, str]]:
    """(what to say, what it does) for the Voice page's main or advanced list."""
    return [(" / ".join(c.examples), c.hint) for c in COMMANDS
            if c.advanced == advanced and not c.hidden]


def nearest(blocks, origin: tuple[float, float] = (0.0, 0.0)):
    return min(blocks, key=lambda b: (b.x - origin[0]) ** 2 + (b.y - origin[1]) ** 2)


def describe_place(x: float, y: float) -> str:
    """Where a table point is, as the arm faces: +X ahead, +Y to its left."""
    side = "on my left" if y > SIDE_MM else "on my right" if y < -SIDE_MM else "straight ahead"
    depth = "close to me" if x < NEAR_MM else "far from me" if x > FAR_MM else "in the middle"
    return f"{side}, {depth}"


def listed(counts: dict[str, int]) -> str:
    parts = [f"{n} {c}" for c, n in counts.items() if n]
    return parts[0] if len(parts) == 1 else ", ".join(parts[:-1]) + " and " + parts[-1]


class Assistant:
    """Turns phrases into station commands and answers in a short sentence."""

    def __init__(self, station) -> None:
        self.station = station
        self.last_reply = ""
        self._lock = threading.Lock()

    def handle(self, text: str, unclear: bool = False) -> str:
        if not normalize(text):
            return ""
        intent = parse(text)
        with self._lock:
            reply = self._handle(intent, unclear)
            if intent is None or intent.command.name != "repeat":
                self.last_reply = reply
            return reply

    def _handle(self, intent: Intent | None, unclear: bool) -> str:
        if intent is None:
            if unclear:
                return "Sorry, I didn't catch that."
            return "Sorry, I don't know that one. Say help for what I can do."
        command = intent.command
        if unclear and not command.safe:
            return "I didn't catch that clearly; please say it again."
        if command.safe:
            return self._run(intent)
        return self._refusal(command) or self._run(intent)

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
        if not (command.motion or command.starts):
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

    def _run(self, intent: Intent) -> str:
        station = self.station
        name = intent.command.name
        if name == "stop":
            station.stop()
            return "Stopped. This is a software stop, not an emergency stop."
        if name == "end":
            ended = station.end_workflow()
            return f"{ended}." if ended else "Nothing is running."
        if name == "lock":
            station.set_motion_enabled(False)
            return "Motion locked."
        if name == "unlock":
            return "For safety, motion can only be allowed with the button in the footer."
        if name == "help":
            return (f"Hold {TALK_KEY} while you speak. Ask what do you see, or how many red "
                    "blocks there are. Say seek blue, clean up the table, go home, or wave, "
                    "and stop at any time.")
        if name == "repeat":
            return self.last_reply or "I haven't said anything yet."
        if name == "intro":
            return ("I'm KARA, the Kitchen Assistant Robotic Arm. I find colored blocks with "
                    f"my camera and pick them up. Hold {TALK_KEY} and say help to hear what "
                    "I can do.")
        if name == "thanks":
            return "You're welcome. Happy to help."
        if name == "status":
            return self._status()
        if name == "blocks":
            return self._blocks()
        if name == "show":
            station.set_setting("vision.show_blocks", True)
            station.set_setting("vision.show_labels", True)
            return self._blocks()
        if name == "count":
            return self._count(intent.colors)
        if name == "where_block":
            return self._where(intent.colors)
        if name == "picked":
            return self._picked()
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
        if name == "wave":
            station.wave()
            return "Hello! Going home, then waving."
        if name == "seek":
            return self._seek(intent.colors)
        if name == "seek_all":
            return self._seek(BLOCK_COLORS)
        raise ValueError(f"voice command {name} has no action")

    def _seek(self, colors: tuple[str, ...]) -> str:
        station = self.station
        if colors:
            refused = station.set_setting("seek.colors", list(colors))
            if refused:
                return f"I couldn't choose {' and '.join(colors)}: {refused}"
        chosen = " and ".join(station.settings.seek.colors) or "no"
        station.start_seek()
        if station.settings.seek.dry_run:
            return f"Dry run: looking for {chosen} blocks. Nothing will move."
        return f"Seeking {chosen} blocks."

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

    def _visible(self) -> tuple[list, str]:
        """The blocks in view not yet picked, or why they can't be known."""
        state = self.station.state()
        if state.camera.state != "running":
            return [], "The camera isn't running."
        if not state.vision.calibration_ok:
            return [], "I can't place blocks without the table calibration."
        return [b for b in state.vision.blocks if not b.done], ""

    def _blocks(self) -> str:
        blocks, why = self._visible()
        if why:
            return why
        if not blocks:
            return "I don't see any blocks."
        counts = {c: sum(b.color == c for b in blocks) for c in BLOCK_COLORS}
        noun = "block" if len(blocks) == 1 else "blocks"
        stacked = sum(b.level > 0 for b in blocks)
        text = f"I see {len(blocks)} {noun}: {listed(counts)}."
        if stacked:
            text += f" {stacked} {'is' if stacked == 1 else 'are'} stacked."
        return text

    def _count(self, colors: tuple[str, ...]) -> str:
        if not colors:
            return self._blocks()
        blocks, why = self._visible()
        if why:
            return why
        counts = {c: sum(b.color == c for b in blocks) for c in colors}
        if not any(counts.values()):
            return f"I don't see any {' or '.join(colors)} blocks."
        total = sum(counts.values())
        return f"I see {listed(counts)} {'block' if total == 1 else 'blocks'}."

    def _where(self, colors: tuple[str, ...]) -> str:
        blocks, why = self._visible()
        if why:
            return why
        wanted = [b for b in blocks if not colors or b.color in colors]
        what = f"{' or '.join(colors)} block" if colors else "block"
        if not wanted:
            return f"I don't see any {what}s."
        block = nearest(wanted)
        many = len(wanted) > 1
        lead = f"The nearest {what} is" if many else f"The {what} is"
        return f"{lead} {describe_place(block.x, block.y)}."

    def _picked(self) -> str:
        state = self.station.state()
        if not state.picked and not state.failed_picks:
            return "I haven't picked any blocks yet."
        noun = "block" if state.picked == 1 else "blocks"
        text = f"I've picked {state.picked} {noun}"
        return text + (f" and missed {state.failed_picks}." if state.failed_picks else ".")


@dataclass(frozen=True)
class VoiceStatus:
    listening: bool = False
    state: str = "Off"
    microphone: str = ""
    heard: str = ""
    reply: str = ""
    error: str = ""
    model_ready: bool = False
    installing: bool = False
    missing: str = ""
    can_speak: bool = False
    microphones: tuple[str, ...] = field(default_factory=tuple)


class Voice:
    """The listener, the assistant and the speaker, on a thread of their own.

    The microphone is heard only while the talk key is held. Each press starts
    a new turn: it cuts off a spoken reply, and a reply to an earlier turn is
    then only shown, never said, so it can't talk over the next command.
    Phrases are handled one at a time on the voice thread, so the GUI never
    waits on them.
    """

    def __init__(self, station, settings: VoiceSettings, model_path: Path) -> None:
        self.settings = settings
        self.model_path = model_path
        self.assistant = Assistant(station)
        self.speaker = Speaker()
        self._inbox: queue.SimpleQueue[tuple[Heard, int]] = queue.SimpleQueue()
        self._closing = threading.Event()
        self._thread = threading.Thread(target=self._run, name="voice", daemon=True)
        self._listener: Listener | None = None
        self._lock = threading.Lock()
        self._talking = False
        self._released_at = 0.0
        self._turn = 0
        self._status = VoiceStatus(model_ready=model_ready(model_path),
                                   can_speak=self.speaker.available)

    @property
    def status(self) -> VoiceStatus:
        with self._lock:
            status = self._status
        listening = self._listener is not None and self._listener.is_alive()
        state = status.state
        if listening and state == "Ready":
            if self._talking:
                state = "Listening"
            elif self.speaker.speaking():
                state = f"Speaking; press {TALK_KEY} to cut it off"
            else:
                state = f"Hold {TALK_KEY} to talk"
        return replace(status, listening=listening, state=state)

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
            open=self._open, ready=self._ready, failed=self._failed)
        self._listener.start()

    def talk(self, held: bool) -> None:
        """The talk key went down (``held``) or came up."""
        if held:
            if not self._talking:
                self._turn += 1
            self._talking = True
            self.speaker.stop()
            return
        if self._talking:
            self._released_at = time.monotonic()
        self._talking = False

    def _open(self) -> bool:
        # KARA is silent while the key is held, so the microphone never has
        # to close to keep from hearing her.
        return self._talking or time.monotonic() - self._released_at < TAIL_S

    def _say(self, text: str, turn: int) -> None:
        """Speak ``text`` unless the user has started talking since ``turn``."""
        if (text and self.settings.spoken_replies and turn == self._turn
                and not self._open()):
            self.speaker.say(text)

    def announce(self, text: str) -> None:
        """Say something nobody asked for, if voice is on and replies are spoken."""
        if self.status.listening and self.settings.spoken_replies:
            self._set(reply=text)
            self._say(text, self._turn)

    def stop_listening(self) -> None:
        listener, self._listener = self._listener, None
        if listener is not None:
            listener.closing.set()
            listener.join(timeout=2)
        self._set(state="Off", microphone="")

    def hear(self, heard: Heard) -> None:
        """A phrase from the microphone, handled in turn on the voice thread."""
        self._inbox.put((heard, self._turn))

    def list_microphones(self) -> None:
        """Find the microphones, on the voice thread. Asked for only when they're
        to be shown: the audio system starts the first time it is asked."""
        if not self.status.missing:
            self._inbox.put((LIST_MICROPHONES, self._turn))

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
        self._set(state="Ready", microphone=microphone)
        log.info('Voice is on with %s. Hold %s and say "help".', microphone, TALK_KEY)

    def _failed(self, error: str) -> None:
        self._set(state="Off", error=error)
        log.warning("Voice: %s", error)

    def _run(self) -> None:
        self._set(missing=missing_packages())
        while not self._closing.is_set():
            try:
                heard, turn = self._inbox.get(timeout=0.1)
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
            self._say(reply, turn)
