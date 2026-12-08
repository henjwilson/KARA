"""The live log: everything the station reports, newest at the bottom."""

from __future__ import annotations

import logging
import time

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor, QGuiApplication, QTextCharFormat, QTextCursor
from PySide6.QtWidgets import (
    QCheckBox,
    QHBoxLayout,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from core.log import LogBuffer
from gui import theme

POLL_MS = 100
MAX_LINES = 5000


class ConsolePanel(QWidget):
    def __init__(self, buffer: LogBuffer) -> None:
        super().__init__()
        self.buffer = buffer
        self._seq = 0
        self._formats: dict[int, QTextCharFormat] = {}

        self.toggle = QPushButton()
        self.toggle.setObjectName("sidebarToggle")
        self.toggle.setToolTip("Collapse or expand console")
        self.toggle.setFixedWidth(34)
        self.follow = QCheckBox("Scroll")
        self.follow.setMinimumWidth(68)
        self.follow.setChecked(True)
        self.follow.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.follow.setToolTip("Scroll to new log messages automatically; untick to pause while "
                               "reading")
        clear = QPushButton("Clear")
        clear.setObjectName("consoleAction")
        clear.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        clear.clicked.connect(self.clear)
        copy = QPushButton("Copy")
        copy.setObjectName("consoleAction")
        copy.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        copy.setToolTip("Copy the selection, or everything if nothing is selected")
        copy.clicked.connect(self.copy)

        bar = QHBoxLayout()
        bar.setContentsMargins(8, 4, 4, 4)
        bar.setSpacing(4)

        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setMaximumBlockCount(MAX_LINES)
        self.text.setLineWrapMode(QPlainTextEdit.LineWrapMode.WidgetWidth)
        self.text.setObjectName("console")
        self.controls = QWidget()
        controls_layout = QHBoxLayout(self.controls)
        controls_layout.setContentsMargins(0, 0, 0, 0)
        controls_layout.setSpacing(4)
        controls_layout.addWidget(self.follow)
        controls_layout.addWidget(clear)
        controls_layout.addWidget(copy)
        bar.addWidget(self.controls)
        bar.addStretch(1)
        bar.addWidget(self.toggle)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        layout.addLayout(bar)
        layout.addWidget(self.text)

        self.follow.toggled.connect(self._follow_changed)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.poll)
        self._timer.start(POLL_MS)

    def _format(self, level: int) -> QTextCharFormat:
        if level not in self._formats:
            fmt = QTextCharFormat()
            name = logging.getLevelName(level)
            fmt.setForeground(QColor(theme.LEVEL_COLORS.get(name, theme.TEXT)))
            self._formats[level] = fmt
        return self._formats[level]

    def poll(self) -> None:
        lines = self.buffer.since(self._seq)
        if not lines:
            return
        self._seq = lines[-1].seq
        document = self.text.document()
        bar = self.text.verticalScrollBar()
        top = self.text.firstVisibleBlock()
        top_number, into_top = top.blockNumber(), bar.value() - top.firstLineNumber()
        blocks_before, added = document.blockCount(), 0
        cursor = QTextCursor(document)
        cursor.movePosition(QTextCursor.MoveOperation.End)
        for line in lines:
            stamp = time.strftime("%H:%M:%S", time.localtime(line.created))
            text = f"{stamp}  {line.text}\n"
            cursor.insertText(text, self._format(line.level))
            added += text.count("\n")
        if self.follow.isChecked():
            bar.setValue(bar.maximum())
            return
        # Paused: keep the line being read where it is, even once the console
        # is full and its oldest lines are dropped.
        removed = blocks_before + added - document.blockCount()
        anchor = document.findBlockByNumber(top_number - removed)
        if top_number >= removed and anchor.isValid():
            bar.setValue(anchor.firstLineNumber() + into_top)
        else:
            bar.setValue(0)

    def _follow_changed(self, follow: bool) -> None:
        if follow:
            bar = self.text.verticalScrollBar()
            bar.setValue(bar.maximum())

    def clear(self) -> None:
        self.text.clear()

    def copy(self) -> None:
        selected = self.text.textCursor().selectedText().replace("\u2029", "\n")
        QGuiApplication.clipboard().setText(selected or self.text.toPlainText())

    def set_collapsed(self, collapsed: bool) -> None:
        self.controls.setVisible(not collapsed)
        self.text.setVisible(not collapsed)
