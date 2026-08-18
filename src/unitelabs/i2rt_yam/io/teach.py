"""
Named taught positions, persisted to disk.

The lab workflow this serves: put the arm in relax (gravity-comp) mode, guide
it by hand to a deck position, capture the joint readout under a name, and
replay that name later — across connector restarts. This module owns only the
store; reading the pose to capture and moving to a retrieved pose are the
robot proxy's job.
"""

from __future__ import annotations

import json
import os
import re
import tempfile
import threading
from pathlib import Path

from ._errors import UnknownPositionError, YamError
from ._types import JointVector

_STORE_VERSION = 1

_NAME_PATTERN = re.compile(r"^[A-Za-z0-9][A-Za-z0-9 _.\-]{0,63}$")
"""
Names are only ever dict keys, but they show up in SiLA calls, log lines, and
the JSON file, so they are validated defensively: printable, bounded, and with
no path-separator characters that could read as traversal if a future change
ever does turn them into file names.
"""


class TaughtPositionStore:
    """
    A JSON-backed store of named joint configurations.

    Writes are atomic (temp file + ``os.replace`` in the same directory), so a
    crash mid-save leaves the previous file intact rather than a truncated
    one. All methods are thread-safe behind a single lock; the in-memory dict
    is authoritative after construction, so external edits to the file while
    the connector runs are overwritten on the next capture/delete.
    """

    def __init__(self, path: str | Path) -> None:
        self._path = Path(path)
        self._lock = threading.Lock()
        self._positions: dict[str, JointVector] = self._load()

    @property
    def path(self) -> Path:
        """Where the store is persisted."""
        return self._path

    def capture(self, name: str, position: JointVector) -> None:
        """
        Save a position under a name, overwriting any previous holder.

        Args:
            name: The name to store it under.
            position: The configuration to store, typically the current joint
                readout after hand-guiding.

        Raises:
            ValueError: If the name is empty, too long, or contains
                characters outside letters, digits, space, ``_ . -``.
            YamError: If the store file cannot be written.
        """
        _validate_name(name)
        with self._lock:
            self._positions[name] = position
            self._save()

    def get(self, name: str) -> JointVector:
        """
        Look up a taught position by name.

        Args:
            name: The name it was captured under.

        Returns:
            The stored configuration.

        Raises:
            UnknownPositionError: If nothing is stored under that name.
        """
        with self._lock:
            try:
                return self._positions[name]
            except KeyError:
                message = f"No taught position named {name!r}. Known names: {sorted(self._positions) or 'none'}."
                raise UnknownPositionError(message) from None

    def list_names(self) -> list[str]:
        """
        List all taught position names.

        Returns:
            The names, sorted alphabetically.
        """
        with self._lock:
            return sorted(self._positions)

    def delete(self, name: str) -> None:
        """
        Remove a taught position.

        Args:
            name: The name to remove.

        Raises:
            UnknownPositionError: If nothing is stored under that name.
            YamError: If the store file cannot be written.
        """
        with self._lock:
            if name not in self._positions:
                message = f"No taught position named {name!r}. Known names: {sorted(self._positions) or 'none'}."
                raise UnknownPositionError(message)
            del self._positions[name]
            self._save()

    def _load(self) -> dict[str, JointVector]:
        """
        Read the store file, tolerating absence but not corruption.

        A missing file is a normal first boot. A present-but-unreadable file
        is NOT silently treated as empty: doing so would clobber every taught
        position on the next capture, which for a lab user is data loss.

        Returns:
            The parsed positions.

        Raises:
            YamError: If the file exists but cannot be parsed.
        """
        try:
            raw = self._path.read_text(encoding="utf-8")
        except FileNotFoundError:
            return {}
        except OSError as error:
            message = f"Cannot read taught-position store {self._path}: {error}."
            raise YamError(message) from error
        try:
            document = json.loads(raw)
            positions = {
                str(name): JointVector(
                    joints=tuple(float(value) for value in entry["joints"]),
                    gripper=None if entry.get("gripper") is None else float(entry["gripper"]),
                )
                for name, entry in document["positions"].items()
            }
        except (KeyError, TypeError, ValueError) as error:
            message = (
                f"Taught-position store {self._path} is corrupt ({error}); refusing to start with an "
                "empty store because the next capture would overwrite it. Fix or move the file."
            )
            raise YamError(message) from error
        return positions

    def _save(self) -> None:
        """
        Atomically persist the store. Caller must hold the lock.

        Raises:
            YamError: If the file cannot be written.
        """
        document = {
            "version": _STORE_VERSION,
            "positions": {
                name: {"joints": list(position.joints), "gripper": position.gripper}
                for name, position in self._positions.items()
            },
        }
        try:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            # Write-then-rename in the same directory: os.replace is atomic on
            # POSIX, so readers see either the old file or the new, never a
            # torn write.
            descriptor, temporary = tempfile.mkstemp(dir=self._path.parent, prefix=self._path.name, suffix=".tmp")
            try:
                with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
                    json.dump(document, handle, indent=2)
                Path(temporary).replace(self._path)
            except BaseException:
                Path(temporary).unlink(missing_ok=True)
                raise
        except OSError as error:
            message = f"Cannot write taught-position store {self._path}: {error}."
            raise YamError(message) from error


def _validate_name(name: str) -> None:
    if not _NAME_PATTERN.fullmatch(name):
        message = (
            f"Invalid position name {name!r}: use 1-64 characters from letters, digits, space, '_', '.', '-', "
            "starting with a letter or digit."
        )
        raise ValueError(message)
