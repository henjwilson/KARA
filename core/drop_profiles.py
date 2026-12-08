"""Named drop-calibration profiles.

A profile is a set of drop measurements: the drops M M counts as done and the
pairs seek's correction is fitted from. Default is the original coordinate log
and the pair sets stored in the table calibration file, left where they are.
Every other profile is a folder of its own, so nothing is shared:

    <profiles>/<name>/drops.csv        its drop measurements, only appended to
    <profiles>/<name>/drop_sets.json   its pairs from earlier table maps

The pairs in a log only count for the table map they were taken with, so when
the map changes each profile's pairs are stored in its own ``drop_sets.json``,
as the table calibration file does for Default.
"""

from __future__ import annotations

import csv
import json
import logging
import re
import shutil
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import core  # noqa: F401  (puts OpenCV/ on the import path)
from core.calibration import CSV_HEADER
from drop_pairs import archive_pairs

log = logging.getLogger(__name__)

DEFAULT = "Default"
DROPS_FILE = "drops.csv"
ARCHIVE_FILE = "drop_sets.json"
NAME_RULE = re.compile(r"[\w][\w -]{0,47}")


@dataclass(frozen=True)
class DropProfile:
    name: str
    csv: Path
    # The stored pair sets; None for Default, whose sets are in the table
    # calibration file.
    archive: Path | None = None

    def stored_sets(self) -> list[dict] | None:
        """This profile's stored pair sets, or None to use the calibration file's."""
        if self.archive is None:
            return None
        if not self.archive.is_file():
            return []
        sets = json.loads(self.archive.read_text(encoding="utf-8"))
        if not isinstance(sets, list):
            raise ValueError(f"{self.archive} is not a list of pair sets")
        return sets

    def with_stored_sets(self, calibration: dict) -> dict:
        """The calibration data with this profile's stored pair sets in it."""
        sets = self.stored_sets()
        return calibration if sets is None else {**calibration, "drop_sets": sets}


@dataclass(frozen=True)
class ProfileStatus:
    name: str = DEFAULT
    names: tuple[str, ...] = (DEFAULT,)
    drops: int = 0
    first: str = ""
    last: str = ""
    location: str = ""
    error: str = ""


def drop_times(path: Path) -> list[str]:
    """When each drop in a log was released: its robot rows with a level,
    which is what M M counts as tested."""
    if not path.is_file():
        return []
    with path.open(newline="", encoding="utf-8") as stream:
        return [row["timestamp"] for row in csv.DictReader(stream)
                if row.get("source") == "robot" and row.get("level") not in (None, "")
                and row.get("timestamp")]


def _local(stamp: str) -> str:
    return datetime.fromisoformat(stamp).astimezone().strftime("%Y-%m-%d %H:%M")


def _write_atomic(path: Path, text: str) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(text, encoding="utf-8")
    temporary.replace(path)


class DropProfiles:
    """The profiles on disk and which one is active.

    ``active`` is replaced, never changed, so other threads can read it.
    """

    def __init__(self, default_csv: Path, directory: Path) -> None:
        self.default = DropProfile(DEFAULT, default_csv)
        self.directory = directory
        self.active = self.default

    def names(self) -> list[str]:
        custom = []
        if self.directory.is_dir():
            custom = sorted((p.name for p in self.directory.iterdir()
                             if (p / DROPS_FILE).is_file() and NAME_RULE.fullmatch(p.name)),
                            key=str.casefold)
        return [DEFAULT, *custom]

    @staticmethod
    def check_name(name: str) -> str:
        name = name.strip()
        if not NAME_RULE.fullmatch(name):
            raise ValueError("Use 1–48 letters, numbers, spaces, _ or -, starting with a "
                             "letter or number.")
        if name.casefold() == DEFAULT.casefold():
            raise ValueError(f"'{DEFAULT}' is the original measurements' name.")
        return name

    def _profile(self, name: str) -> DropProfile:
        folder = self.directory / name
        return DropProfile(name, folder / DROPS_FILE, folder / ARCHIVE_FILE)

    def get(self, name: str) -> DropProfile:
        """An existing profile; ValueError if there is none by that name."""
        if name == DEFAULT:
            return self.default
        profile = self._profile(self.check_name(name))
        if not profile.csv.is_file():
            raise ValueError(f"There is no profile '{name}'.")
        return profile

    def select(self, name: str) -> DropProfile:
        self.active = self.get(name)
        return self.active

    def _taken(self, name: str) -> bool:
        return any(existing.casefold() == name.casefold() for existing in self.names()) \
            or (self.directory / name).exists()

    def create(self, name: str) -> DropProfile:
        """A new profile with no measurements."""
        name = self.check_name(name)
        if self._taken(name):
            raise ValueError(f"Profile '{name}' already exists.")
        profile = self._profile(name)
        profile.csv.parent.mkdir(parents=True)
        profile.csv.write_text(",".join(CSV_HEADER) + "\n", encoding="utf-8")
        return profile

    def rename(self, old: str, new: str) -> DropProfile:
        if old == DEFAULT:
            raise ValueError(f"'{DEFAULT}' can't be renamed.")
        source = self.get(old)
        new = self.check_name(new)
        if new != old and self._taken(new) and new.casefold() != old.casefold():
            raise ValueError(f"Profile '{new}' already exists.")
        source.csv.parent.rename(self.directory / new)
        renamed = self._profile(new)
        if self.active.name == old:
            self.active = renamed
        return renamed

    def delete(self, name: str) -> None:
        if name == DEFAULT:
            raise ValueError(f"'{DEFAULT}' can't be deleted.")
        folder = self.get(name).csv.parent
        shutil.rmtree(folder)
        if self.active.name == name:
            self.active = self.default

    def save(self) -> DropProfile:
        """Make sure the active profile's log is on disk."""
        profile = self.active
        if not profile.csv.is_file():
            profile.csv.parent.mkdir(parents=True, exist_ok=True)
            profile.csv.write_text(",".join(CSV_HEADER) + "\n", encoding="utf-8")
        return profile

    def store_pairs(self, previous: dict) -> None:
        """Store each named profile's pairs from the table map ``previous``,
        which has just been replaced. Default's are stored by the calibration
        itself."""
        for name in self.names()[1:]:
            profile = self._profile(name)
            try:
                sets = profile.stored_sets() or []
                updated = archive_pairs({**previous, "drop_sets": sets}, profile.csv)
                if len(updated) != len(sets):
                    _write_atomic(profile.archive, json.dumps(updated, indent=2) + "\n")
                    log.info("Profile '%s': stored %d drop pair(s) from the old table map.",
                             name, len(updated[-1]["pairs"]))
            except (OSError, ValueError, KeyError, TypeError) as exc:
                log.error("Could not store profile '%s''s drop pairs from the old table "
                          "map: %s. They won't count with the new map.", name, exc)

    def status(self) -> ProfileStatus:
        """What the active profile holds, for display; reads its log."""
        profile = self.active
        location = profile.csv if profile.archive is None else profile.csv.parent
        try:
            times = sorted(drop_times(profile.csv))
            first, last = (_local(times[0]), _local(times[-1])) if times else ("", "")
        except (OSError, ValueError, KeyError) as exc:
            return ProfileStatus(profile.name, tuple(self.names()), location=str(location),
                                 error=f"Could not read {profile.csv}: {exc}")
        return ProfileStatus(profile.name, tuple(self.names()), len(times), first, last,
                             str(location))
