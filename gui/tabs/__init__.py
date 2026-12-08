"""Building blocks shared by the category pages.

A page shows the station's state and sends it commands; it holds no state
of its own that matters to the robot. Setting widgets write through the
station, which validates the value, and follow changes made elsewhere (by a
key, say) on each refresh.
"""

from __future__ import annotations

from collections.abc import Callable

from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QLabel,
    QLayout,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from core.settings import LIMITS
from core.state import StationState
from core.station import Station
from gui import theme


SPARE_COLUMN = 5


class Page(QWidget):
    title = ""

    def __init__(self, station: Station) -> None:
        super().__init__()
        self.station = station
        self.setObjectName("settingsPage")
        self.bound: list = []
        self.column = QVBoxLayout(self)
        self.column.setContentsMargins(20, 16, 20, 20)
        self.column.setSpacing(24)
        # Category selection already names the page; omit a duplicate title.

    def section(self, title: str, *, advanced: bool = False) -> QGridLayout:
        """Add a lightly grouped section; advanced sections disclose on demand."""
        frame = QFrame()
        frame.setObjectName("section")
        grid = QGridLayout(frame)
        grid.setContentsMargins(16, 12, 16, 12)
        grid.setHorizontalSpacing(16)
        grid.setVerticalSpacing(12)
        # An empty last column takes the spare width, so fields keep their size.
        grid.setColumnStretch(SPARE_COLUMN, 1)
        if advanced:
            toggle = QToolButton()
            toggle.setText(title)
            toggle.setObjectName("sectionToggle")
            toggle.setCheckable(True)
            toggle.setChecked(False)
            toggle.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            toggle.setArrowType(Qt.ArrowType.RightArrow)
            def set_expanded(open_: bool) -> None:
                frame.setVisible(open_)
                toggle.setArrowType(Qt.ArrowType.DownArrow if open_ else Qt.ArrowType.RightArrow)

            toggle.toggled.connect(set_expanded)
            self.column.addWidget(toggle)
        else:
            heading = QLabel(title)
            heading.setObjectName("sectionTitle")
            self.column.addWidget(heading)
        self.column.addWidget(frame)
        if advanced:
            frame.hide()
        return grid

    def bind(self, widget):
        self.bound.append(widget)
        return widget

    def finish(self) -> None:
        self.column.addStretch()

    def refresh(self, state: StationState) -> None:
        for widget in self.bound:
            widget.sync()
        self.show_state(state)

    def show_state(self, state: StationState) -> None:
        """Show what changed; pages with live values override this."""


def add_row(grid: QGridLayout, label: str, *widgets: QWidget, tip: str = "") -> int:
    row = grid.rowCount()
    text = QLabel(label)
    if tip:
        text.setToolTip(tip)
        for widget in widgets:
            widget.setToolTip(tip)
    grid.addWidget(text, row, 0)
    for column, widget in enumerate(widgets, start=1):
        # Text ending a row runs to the section's edge, so it wraps only when
        # the section itself is too narrow for it.
        last_text = column == len(widgets) and isinstance(widget, QLabel)
        grid.addWidget(widget, row, column, 1, -1 if last_text else 1)
    return row


def add_wide(grid: QGridLayout, item: QWidget | QLayout, row: int | None = None,
             keep_size: bool = False) -> int:
    """Put ``item`` on a row of its own, across the whole section, so text
    wraps at the section's width. ``keep_size`` keeps a button or a pad of
    buttons at its own size, on the left."""
    row = grid.rowCount() if row is None else row
    place = (row, 0, 1, -1) + ((Qt.AlignmentFlag.AlignLeft,) if keep_size else ())
    if isinstance(item, QLayout):
        grid.addLayout(item, *place)
    else:
        grid.addWidget(item, *place)
    return row


def button(text: str, slot: Callable[[], None], tip: str = "") -> QPushButton:
    widget = QPushButton(text)
    widget.setFocusPolicy(Qt.FocusPolicy.NoFocus)
    widget.clicked.connect(lambda: slot())
    if tip:
        widget.setToolTip(tip)
    return widget


def label(text: str = "", name: str = "") -> QLabel:
    widget = QLabel(text)
    widget.setWordWrap(True)
    widget.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
    if name:
        widget.setObjectName(name)
    return widget


def set_text(widget: QLabel, text: str) -> None:
    if widget.text() != text:
        widget.setText(text)


def set_note(widget: QLabel, text: str) -> None:
    """Text that takes no room while there is nothing to say."""
    set_text(widget, text)
    widget.setVisible(bool(text))


def dot(ok: bool | None) -> str:
    color = theme.MUTED if ok is None else (theme.SUCCESS if ok else theme.DANGER)
    return f'<span style="color:{color}">●</span>'


def confirm(parent: QWidget, title: str, text: str) -> bool:
    answer = QMessageBox.question(parent, title, text,
                                  QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                                  QMessageBox.StandardButton.No)
    return answer == QMessageBox.StandardButton.Yes


class _Wheel:
    """Scrolling the page past a box mustn't change it; only a focused box
    takes the wheel."""

    def wheelEvent(self, event) -> None:  # noqa: N802
        if self.hasFocus():
            super().wheelEvent(event)
        else:
            event.ignore()


class SettingInt(_Wheel, QSpinBox):
    def __init__(self, station: Station, key: str, suffix: str = "",
                 special: str = "") -> None:
        super().__init__()
        self.station, self.key = station, key
        low, high = LIMITS[key]
        self.setRange(int(low), int(high))
        self.setSuffix(suffix)
        if special:
            self.setSpecialValueText(special)
        self.setKeyboardTracking(False)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.sync()
        self.valueChanged.connect(self._changed)

    def sync(self) -> None:
        value = self.station.store.get(self.key)
        if not self.hasFocus() and value != self.value():
            with QSignalBlocker(self):
                self.setValue(value)

    def _changed(self, value: int) -> None:
        if self.station.set_setting(self.key, value):
            with QSignalBlocker(self):
                self.setValue(self.station.store.get(self.key))


class SettingFloat(_Wheel, QDoubleSpinBox):
    def __init__(self, station: Station, key: str, step: float, decimals: int = 2,
                 suffix: str = "", special: str = "") -> None:
        super().__init__()
        self.station, self.key = station, key
        low, high = LIMITS[key]
        self.setDecimals(decimals)
        self.setRange(low, high)
        self.setSingleStep(step)
        self.setSuffix(suffix)
        if special:
            self.setSpecialValueText(special)
        self.setKeyboardTracking(False)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.sync()
        self.valueChanged.connect(self._changed)

    def sync(self) -> None:
        value = self.station.store.get(self.key)
        if not self.hasFocus() and abs(value - self.value()) > 10 ** -self.decimals() / 2:
            with QSignalBlocker(self):
                self.setValue(value)

    def _changed(self, value: float) -> None:
        if self.station.set_setting(self.key, round(value, self.decimals())):
            with QSignalBlocker(self):
                self.setValue(self.station.store.get(self.key))


class SettingCheck(QCheckBox):
    def __init__(self, station: Station, key: str, text: str) -> None:
        super().__init__(text)
        self.station, self.key = station, key
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.sync()
        self.toggled.connect(lambda on: self.station.set_setting(self.key, on))

    def sync(self) -> None:
        value = bool(self.station.store.get(self.key))
        if value != self.isChecked():
            with QSignalBlocker(self):
                self.setChecked(value)


class SettingChoice(_Wheel, QComboBox):
    def __init__(self, station: Station, key: str, choices: list[tuple[str, object]]) -> None:
        super().__init__()
        self.station, self.key = station, key
        self.values = [value for _, value in choices]
        self.addItems([text for text, _ in choices])
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.sync()
        self.currentIndexChanged.connect(self._changed)

    def sync(self) -> None:
        value = self.station.store.get(self.key)
        if value in self.values and self.values.index(value) != self.currentIndex():
            with QSignalBlocker(self):
                self.setCurrentIndex(self.values.index(value))

    def _changed(self, index: int) -> None:
        self.station.set_setting(self.key, self.values[index])


class HoldButton(QPushButton):
    """Acts like holding ``key`` down for as long as it is pressed."""

    def __init__(self, station: Station, text: str, key: str, tip: str = "") -> None:
        super().__init__(text)
        self.setObjectName("jog")
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.setAutoRepeat(False)
        if tip:
            self.setToolTip(tip)
        self.pressed.connect(lambda: station.key_press(key))
        self.released.connect(lambda: station.key_release(key))
