"""
Taught-position store for the bench scripts.

The connector is deliberately stateless -- ``WaypointMotionController`` takes the
poses it is given and keeps nothing -- so persistence is the caller's job. These
scripts are that caller, and this is where their poses live.

The on-disk format is unchanged from the store that used to sit in
``io/teach.py``, so existing ``positions.json`` files keep working:

    {"version": 1, "positions": {"home": {"joints": [j1..j6], "gripper": 0.0}}}

Six arm joints in radians; the gripper, when fitted, normalized to ``[0, 1]``.
That is the space ``get_joint_pos()`` reports in and ``command_joint_pos()``
accepts, so captured poses replay without conversion.
"""

from __future__ import annotations

import json
import os
import re
import tempfile
import threading
from pathlib import Path

from unitelabs.i2rt_yam.io import JointVector, UnknownPositionError, YamError

_STORE_VERSION = 1

_NAME_PATTERN = re.compile(r"^[A-Za-z0-9][A-Za-z0-9 _.\-]{0,63}$")
"""Printable, bounded, and free of path separators."""


class TaughtPositionStore:
    """
    A JSON-backed store of named joint configurations.

    Writes are atomic (temp file plus ``os.replace`` in the same directory), so
    an interrupted save leaves the previous file intact rather than a truncated
    one. Thread-safe behind a single lock.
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
            position: The configuration to store.

        Raises:
            ValueError: If the name is empty, too long, or contains characters
                outside letters, digits, space, ``_ . -``.
            YamError: If the store file cannot be written.
        """
        if not _NAME_PATTERN.fullmatch(name):
            message = (
                f"Invalid position name {name!r}: use 1-64 characters from letters, digits, space, '_', '.', '-', "
                "starting with a letter or digit."
            )
            raise ValueError(message)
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

        A missing file is a normal first run. A present-but-unreadable file is
        NOT treated as empty: that would let the next capture overwrite every
        taught position, which is data loss.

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
            return {
                str(name): JointVector(
                    joints=tuple(float(value) for value in entry["joints"]),
                    gripper=None if entry.get("gripper") is None else float(entry["gripper"]),
                )
                for name, entry in document["positions"].items()
            }
        except (KeyError, TypeError, ValueError) as error:
            message = (
                f"Taught-position store {self._path} is corrupt ({error}); refusing to start with an empty "
                "store because the next capture would overwrite it. Fix or move the file."
            )
            raise YamError(message) from error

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
