"""The category list on the right."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import QListWidget

CATEGORIES = ("Camera", "Main", "Seek/Pick", "Calibrate", "Cal. Drop", "Detection",
              "Workspace", "Connection")


class Navigation(QListWidget):
    """Choosing a category only changes which settings are shown."""

    category_changed = Signal(int)

    def __init__(self) -> None:
        super().__init__()
        self.setObjectName("navigation")
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.addItems(CATEGORIES)
        self.setCurrentRow(0)
        self.currentRowChanged.connect(self.category_changed)

    def select(self, name: str) -> None:
        self.setCurrentRow(CATEGORIES.index(name))
