"""Grouped, compact category navigation."""

from __future__ import annotations

from PySide6.QtCore import Qt, QSize, Signal
from PySide6.QtWidgets import QListWidget, QListWidgetItem
from PySide6.QtGui import QColor, QFont

CATEGORIES = ("Camera", "Main", "Seek/Pick", "Voice", "Calibrate", "Cal. Drop", "Detection",
              "Workspace", "Connection")
GROUPS = (("WORKSTATION", CATEGORIES[:4]), ("CALIBRATION", CATEGORIES[4:6]),
          ("CONFIGURATION", CATEGORIES[6:]))


class Navigation(QListWidget):
    """List category rows beneath separate, non-selectable section headings."""

    category_changed = Signal(int)

    def __init__(self) -> None:
        super().__init__()
        self.setObjectName("navigation")
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setWordWrap(False)
        self._rows: dict[str, QListWidgetItem] = {}
        for heading, categories in GROUPS:
            title = QListWidgetItem(heading)
            title.setFlags(Qt.ItemFlag.NoItemFlags)
            title.setData(Qt.ItemDataRole.UserRole, None)
            title.setSizeHint(QSize(160, 36))
            title.setTextAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
            title.setForeground(QColor("#858C96"))
            title.setFont(QFont("", 9, QFont.Weight.DemiBold))
            self.addItem(title)
            for index, category in enumerate(categories):
                item = QListWidgetItem(category)
                item.setData(Qt.ItemDataRole.UserRole, CATEGORIES.index(category))
                item.setForeground(QColor("#E8EAED"))
                if index == len(categories) - 1:
                    item.setSizeHint(QSize(160, 44))
                self.addItem(item)
                self._rows[category] = item
        self.itemClicked.connect(self._clicked)
        self.select("Camera")

    def _clicked(self, item: QListWidgetItem) -> None:
        index = item.data(Qt.ItemDataRole.UserRole)
        if index is not None:
            self.category_changed.emit(index)

    @property
    def current_category(self) -> str:
        item = self.currentItem()
        return item.text() if item and item.data(Qt.ItemDataRole.UserRole) is not None else "Camera"

    def select(self, name: str) -> None:
        self.setCurrentItem(self._rows[name])
        self.category_changed.emit(CATEGORIES.index(name))
