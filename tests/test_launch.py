"""KARA started the way a user starts it, and stopped from the terminal."""

from __future__ import annotations

import hashlib
import json
import os
import signal
import subprocess
import sys
import threading
import time

import pytest
from conftest import DATA_FILES, REPO, free_port

# No machine has a camera at this index, so the test never takes a real one.
NO_CAMERA = 16
START_TIMEOUT_S = 60.0
STOP_TIMEOUT_S = 20.0


def digest(path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Launched:
    """launch_kara_gui.py run from another folder, its output collected as it comes."""

    def __init__(self, folder, settings) -> None:
        env = dict(os.environ, KARA_SETTINGS=str(settings))
        self.process = subprocess.Popen(
            [sys.executable, str(REPO / "launch_kara_gui.py")], cwd=folder, env=env,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines: list[str] = []
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self) -> None:
        for line in self.process.stdout:
            self.lines.append(line.rstrip("\n"))

    def wait_for(self, text: str, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and self.process.poll() is None:
            if any(text in line for line in self.lines):
                return True
            time.sleep(0.05)
        return any(text in line for line in self.lines)

    def stop(self, number: int) -> int | None:
        self.process.send_signal(number)
        try:
            code = self.process.wait(timeout=STOP_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
            return None
        self._reader.join(timeout=5)
        return code


@pytest.mark.skipif(sys.platform == "win32", reason="Ctrl+C and kill are POSIX signals here")
def test_launched_from_any_folder_and_stopped_from_the_terminal(tmp_path):
    settings = tmp_path / "settings.json"
    settings.write_text(json.dumps({"connection": {"auto_connect": False, "port": free_port()},
                                    "camera": {"device": NO_CAMERA}}))
    data = {name: digest(path) for name, path in DATA_FILES.items()}
    for number in (signal.SIGINT, signal.SIGTERM):
        kara = Launched(tmp_path, settings)
        assert kara.wait_for("KARA ready", START_TIMEOUT_S), "\n".join(kara.lines)
        assert any("Motion is locked" in line for line in kara.lines)
        code = kara.stop(number)
        output = "\n".join(kara.lines)
        assert code == 0, f"{signal.Signals(number).name} left KARA {code=}:\n{output}"
        assert "Shutting down..." in output and "Stopped. Connection closed." in output
        assert "Traceback" not in output
    assert {name: digest(path) for name, path in DATA_FILES.items()} == data
