"""Detection: what counts as a block, what is drawn, and what is seen."""

from __future__ import annotations

from PySide6.QtWidgets import QPlainTextEdit

from core.settings import BLOCK_COLORS
from core.state import StationState
from gui.tabs import Page, SettingCheck, SettingFloat, add_row, add_wide, label, set_text

OVERLAYS = (("vision.show_markers", "Markers"), ("vision.show_border", "Blue table boundary"),
            ("vision.show_reach", "Green reach outline  (Z)"), ("vision.show_blocks", "Blocks"),
            ("vision.show_labels", "Block labels"), ("vision.show_ignored", "Ignored blocks"),
            ("vision.show_hud", "Status text"))


class DetectionPage(Page):
    title = "Detection"

    def __init__(self, station) -> None:
        super().__init__(station)
        grid = self.section("Advanced Detection", advanced=True)
        add_row(grid, "Minimum area", self.bind(SettingFloat(
            station, "vision.min_area_px", 50.0, 0, " px")),
            tip="Smaller color blobs are noise")
        add_row(grid, "Minimum fill", self.bind(SettingFloat(station, "vision.min_fill", 0.05)),
                tip="Share of its fitted rectangle a blob must fill to be a block")
        add_row(grid, "Border margin", self.bind(SettingFloat(
            station, "vision.border_margin_px", 5.0, 0, " px")),
            tip="How far outside the blue boundary a block's center may sit and count")
        add_row(grid, "Tracking jump", self.bind(SettingFloat(
            station, "vision.max_jump_px", 5.0, 0, " px")),
            tip="A block that moves further between frames starts a new track")

        grid = self.section("Overlays")
        for index, (key, text) in enumerate(OVERLAYS):
            grid.addWidget(self.bind(SettingCheck(station, key, text)), index // 2, index % 2)

        grid = self.section("Seen now")
        self.counts = label(name="value")
        add_wide(grid, self.counts, 0)
        self.blocks = QPlainTextEdit()
        self.blocks.setReadOnly(True)
        self.blocks.setMinimumHeight(110)
        add_wide(grid, self.blocks, 1)
        self.ignored = label(name="muted")
        add_wide(grid, self.ignored, 2)
        self.finish()

    def show_state(self, state: StationState) -> None:
        vision = state.vision
        counts = "   ".join(f"{c} {vision.counts.get(c, 0)}" for c in BLOCK_COLORS)
        set_text(self.counts, f"{counts}   towers {len(vision.towers)}   "
                 f"processing {vision.processing_ms:.0f} ms/frame")
        rows = [f"{b.color:7} X {b.x:7.1f}  Y {b.y:7.1f}  level {b.level}  "
                f"{'?' if b.yaw is None else f'{b.yaw:4.0f}'} deg  "
                f"{'done' if b.done else ('steady' if b.steady else 'no good fit')}"
                for b in vision.blocks]
        text = "\n".join(rows) or "No tracked blocks inside the blue boundary."
        if self.blocks.toPlainText() != text:
            self.blocks.setPlainText(text)
        ignored = sorted(set(vision.ignored))
        set_text(self.ignored, "Ignored: " + "; ".join(ignored) if ignored else
                 "No ignored blocks.")
