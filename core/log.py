"""One log for the whole station: messages, prints and crashes.

The vision and planning modules report through ``print``, so standard output
and standard error are turned into log records line by line. Records go to the
terminal and to a bounded in-memory buffer that the GUI console reads.
"""

from __future__ import annotations

import io
import logging
import sys
import threading
import traceback
from collections import deque
from dataclasses import dataclass

LOGGER_NAME = "kara"
BUFFER_LINES = 5000
FORMAT = "%(asctime)s %(levelname)-7s %(name)s: %(message)s"


@dataclass(frozen=True)
class LogLine:
    seq: int
    created: float
    level: int
    name: str
    text: str


class LogBuffer(logging.Handler):
    """The most recent records, numbered so a reader can ask for what's new."""

    def __init__(self, capacity: int = BUFFER_LINES) -> None:
        super().__init__()
        self._lines: deque[LogLine] = deque(maxlen=capacity)
        self._seq = 0
        self._lock_lines = threading.Lock()

    def emit(self, record: logging.LogRecord) -> None:
        text = record.getMessage()
        if record.exc_info:
            text += "\n" + "".join(traceback.format_exception(*record.exc_info)).rstrip()
        with self._lock_lines:
            self._seq += 1
            self._lines.append(LogLine(self._seq, record.created, record.levelno,
                                       record.name, text))

    def since(self, seq: int) -> list[LogLine]:
        """The lines after ``seq``; reading from the end, it costs only what is new."""
        new = []
        with self._lock_lines:
            for line in reversed(self._lines):
                if line.seq <= seq:
                    break
                new.append(line)
        new.reverse()
        return new

    def clear(self) -> None:
        with self._lock_lines:
            self._lines.clear()


class _LineWriter(io.TextIOBase):
    """A stream that logs each complete line written to it."""

    encoding = "utf-8"

    def __init__(self, logger: logging.Logger, level: int, fallback) -> None:
        super().__init__()
        self._logger = logger
        self._level = level
        self._fallback = fallback
        self._local = threading.local()

    def writable(self) -> bool:
        return True

    def write(self, text: str) -> int:
        local = self._local
        if getattr(local, "busy", False):
            # Logging itself failed and is reporting it on this stream.
            if self._fallback is not None:
                self._fallback.write(text)
            return len(text)
        pending = getattr(local, "pending", "") + text
        *lines, local.pending = pending.split("\n")
        local.busy = True
        try:
            for line in lines:
                if line.strip():
                    self._logger.log(self._level, line.rstrip())
        finally:
            local.busy = False
        return len(text)

    def flush(self) -> None:
        if self._fallback is not None:
            self._fallback.flush()


_buffer: LogBuffer | None = None


def setup(level: int = logging.INFO, capture_prints: bool = True) -> LogBuffer:
    """Route logging, prints and uncaught exceptions to the terminal and the
    console buffer. Calling it again returns the same buffer."""
    global _buffer
    if _buffer is not None:
        return _buffer
    root = logging.getLogger()
    root.setLevel(level)
    # Every parol6 client logs its socket settings when it connects; only its
    # warnings and errors are worth a line in the console.
    logging.getLogger("parol6.client.async_client").setLevel(max(level, logging.WARNING))
    formatter = logging.Formatter(FORMAT, datefmt="%H:%M:%S")
    terminal = sys.__stderr__
    if terminal is not None:
        handler = logging.StreamHandler(terminal)
        handler.setFormatter(formatter)
        root.addHandler(handler)
    _buffer = LogBuffer()
    root.addHandler(_buffer)
    if capture_prints:
        sys.stdout = _LineWriter(logging.getLogger(LOGGER_NAME), logging.INFO, sys.__stdout__)
        sys.stderr = _LineWriter(logging.getLogger(LOGGER_NAME), logging.WARNING, sys.__stderr__)
    sys.excepthook = _log_uncaught
    threading.excepthook = _log_thread_crash
    return _buffer


def _log_uncaught(exc_type, exc, tb) -> None:
    if issubclass(exc_type, KeyboardInterrupt):
        sys.__excepthook__(exc_type, exc, tb)
        return
    logging.getLogger(LOGGER_NAME).error("Unexpected error", exc_info=(exc_type, exc, tb))


def _log_thread_crash(args: threading.ExceptHookArgs) -> None:
    if args.exc_type is SystemExit:
        return
    name = args.thread.name if args.thread is not None else "thread"
    logging.getLogger(LOGGER_NAME).error(
        "Unexpected error in %s", name,
        exc_info=(args.exc_type, args.exc_value, args.exc_traceback))
