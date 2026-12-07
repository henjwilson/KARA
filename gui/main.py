"""Start the KARA station window."""

from __future__ import annotations

import logging
import signal
import sys

from PySide6.QtCore import QEvent
from PySide6.QtWidgets import QApplication, QMessageBox

from core import log as station_log
from core.settings import SettingsStore
from core.station import Station
from gui.layout import MainWindow
from gui.theme import STYLESHEET

log = logging.getLogger("kara")


def main(argv: list[str] | None = None) -> int:
    buffer = station_log.setup()
    app = QApplication(argv if argv is not None else sys.argv)
    app.setApplicationName("KARA")
    app.setStyleSheet(STYLESHEET)
    try:
        station = Station(SettingsStore())
    except ImportError as exc:
        log.error("%s", exc)
        QMessageBox.critical(None, "KARA can't start", str(exc))
        return 1
    window = MainWindow(station, buffer)
    window.show()
    station.start()
    # Ctrl+C or a kill from the terminal quits without the window's confirmation,
    # which nobody would be there to answer; the arm is still stopped below.
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: app.quit())
    log.info("KARA ready. Motion is locked until you allow it (footer or Connection).")
    try:
        return app.exec()
    finally:
        station.close()
        # Delete the window while Qt is still up: left to Python's exit, its
        # objects are destroyed in an order that crashes Qt.
        window.deleteLater()
        app.sendPostedEvents(None, QEvent.Type.DeferredDelete)


if __name__ == "__main__":
    raise SystemExit(main())
