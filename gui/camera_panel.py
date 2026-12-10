"""The processed camera view, scaled to fit without changing its shape."""

from __future__ import annotations

import numpy as np
from pathlib import Path

from PySide6.QtCore import QRect, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPainterPath
from PySide6.QtWidgets import QSizePolicy, QWidget

from core.station import Station
from gui import theme

REFRESH_MS = 33
OFFLINE_PLACEHOLDER = QImage(str(Path(__file__).resolve().parents[1]
                                 / "assets" / "camera_offline_placeholder.png"))
REFERENCE_IMAGE = QImage(str(Path(__file__).resolve().parents[1]
                             / "snapshots" / "kara-20261208-012408.png"))


class CameraView(QWidget):
    """Shows the station's latest annotated frame. Clicking it takes the
    keyboard back from any input field, so keys drive the robot again."""

    double_clicked = Signal()

    def __init__(self, station: Station) -> None:
        super().__init__()
        self.station = station
        self.setObjectName("cameraFrame")
        self.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMinimumSize(240, 135)
        self._image: QImage | None = None
        self._array: np.ndarray | None = None
        self._state = ""
        self._reference_overlay = False
        self._reference_opacity = 0.45
        self.shown_id = 0
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.poll)
        self._timer.start(REFRESH_MS)

    def set_reference_overlay(self, enabled: bool, opacity: float = 0.45) -> None:
        """Show the saved full-table snapshot over the live camera frame."""
        self._reference_overlay = enabled
        self._reference_opacity = max(0.0, min(1.0, opacity))
        self.update()

    def poll(self) -> None:
        state = self.station.camera.status.state
        if state not in ("running", "lost"):
            # A stopped camera shows why, not its last frame.
            if self._image is not None or state != self._state:
                self._image = None
                self.update()
            self._state = state
            return
        self._state = state
        frame_id, view = self.station.latest_view()
        if view is None or frame_id == self.shown_id:
            return
        self.shown_id = frame_id
        # The view is never written to after it is published, so it can back
        # the image directly.
        self._array = np.ascontiguousarray(view)
        height, width = self._array.shape[:2]
        self._image = QImage(self._array.data, width, height, 3 * width,
                             QImage.Format.Format_BGR888)
        self.update()

    def image_rect(self) -> QRect:
        if self._image is None:
            return QRect()
        size = self._image.size().scaled(self.size(), Qt.AspectRatioMode.KeepAspectRatio)
        x = (self.width() - size.width()) // 2
        y = (self.height() - size.height()) // 2
        return QRect(x, y, size.width(), size.height())

    def paintEvent(self, event) -> None:  # noqa: N802
        painter = QPainter(self)
        # Paint the letterbox area with the workspace surface, then clip the
        # actual fitted image. The processed frame already contains its
        # detection overlays, so one clip rounds both without touching pixels
        # or adding work to the camera processing path.
        painter.fillRect(self.rect(), QColor(theme.PANEL))
        if self._image is not None:
            rect = self.image_rect()
            path = QPainterPath()
            path.addRoundedRect(QRectF(rect), 12, 12)
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            painter.setClipPath(path)
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            painter.drawImage(rect, self._image)
            if self._reference_overlay and not REFERENCE_IMAGE.isNull():
                painter.setOpacity(self._reference_opacity)
                painter.drawImage(rect, REFERENCE_IMAGE)
                painter.setOpacity(1.0)
        else:
            status = self.station.camera.status
            if status.state == "stopped" and not OFFLINE_PLACEHOLDER.isNull():
                size = OFFLINE_PLACEHOLDER.size().scaled(
                    self.size(), Qt.AspectRatioMode.KeepAspectRatio)
                rect = QRect((self.width() - size.width()) // 2,
                             (self.height() - size.height()) // 2,
                             size.width(), size.height())
                path = QPainterPath()
                path.addRoundedRect(QRectF(rect), 13, 13)
                painter.setRenderHint(QPainter.RenderHint.Antialiasing)
                painter.setClipPath(path)
                painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
                painter.drawImage(rect, OFFLINE_PLACEHOLDER)
                painter.end()
                return
            text = status.message or {"stopped": "Camera stopped",
                                      "opening": "Opening camera..."}.get(status.state, "")
            painter.setPen(QColor(theme.MUTED))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, text or "No camera")
        painter.end()

    def mouseDoubleClickEvent(self, event) -> None:  # noqa: N802
        self.double_clicked.emit()
