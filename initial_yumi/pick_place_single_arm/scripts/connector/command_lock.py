"""Cross-process serialization for the connector's single command slot."""

from __future__ import annotations

import ctypes
import hashlib
import json
import os
import time
from pathlib import Path

from connector.process_recovery import read_json_if_available


class CommandLock:
    """Serialize access to the connector's single command-file slot.

    Windows clients share a named kernel mutex. Other platforms share an atomic
    directory containing owner metadata so independent host processes cannot
    overwrite each other's commands.

    Attributes:
        path: Portable lock directory and source for the Windows mutex name.
        timeout_s: Maximum number of seconds allowed for lock acquisition.
    """

    def __init__(self, path: Path, timeout_s: float) -> None:
        """Configure the shared lock without acquiring it.

        Args:
            path: Runtime lock path unique to one connector instance.
            timeout_s: Maximum number of seconds to wait during acquisition.
        """
        self.path = path
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.timeout_s = timeout_s
        self.handle: int | None = None

    def __enter__(self) -> CommandLock:
        """Acquire the platform-appropriate interprocess lock.

        Returns:
            This acquired lock instance.

        Raises:
            OSError: If the platform lock cannot be created.
            TimeoutError: If another process retains the lock past the deadline.
        """
        if os.name == "nt":
            return self._enter_windows()
        return self._enter_directory()

    def _enter_windows(self) -> CommandLock:
        """Acquire a named Windows mutex derived from the runtime path.

        Returns:
            This instance after owning the mutex.

        Raises:
            OSError: If Windows cannot create the mutex handle.
            TimeoutError: If the mutex is not acquired before ``timeout_s``.
        """
        kernel32 = ctypes.windll.kernel32
        digest = hashlib.sha256(str(self.path.resolve()).lower().encode()).hexdigest()[:20]
        self.handle = kernel32.CreateMutexW(None, False, f"Local\\YumiConnectorCommand_{digest}")
        if not self.handle:
            raise OSError("CreateMutexW failed for Isaac connector command lock")
        wait_result = kernel32.WaitForSingleObject(
            self.handle, max(1, int(self.timeout_s * 1000))
        )
        if wait_result not in (0x00000000, 0x00000080):
            kernel32.CloseHandle(self.handle)
            self.handle = None
            raise TimeoutError("Another host process owns the Isaac connector command slot")
        return self

    def _enter_directory(self) -> CommandLock:
        """Acquire an atomic directory lock on non-Windows platforms.

        Returns:
            This instance after creating the lock directory and owner record.

        Raises:
            TimeoutError: If a live owner retains the directory past the deadline.
        """
        deadline = time.monotonic() + self.timeout_s
        while True:
            try:
                self.path.mkdir()
                (self.path / "owner.json").write_text(
                    json.dumps({"pid": os.getpid(), "created": time.time()}),
                    encoding="utf-8",
                )
                return self
            except FileExistsError:
                if self._remove_abandoned_lock():
                    continue
                if time.monotonic() >= deadline:
                    raise TimeoutError("Another host process owns the Isaac connector command slot")
                time.sleep(0.1)

    def _remove_abandoned_lock(self) -> bool:
        """Remove a directory lock whose owner exited or exceeded its lease.

        Returns:
            ``True`` when an abandoned lock was removed; otherwise ``False``.

        Notes:
            A lock older than 180 seconds is treated as abandoned even when its
            recorded process identifier appears alive.
        """
        try:
            age = time.time() - self.path.stat().st_mtime
            owner = read_json_if_available(self.path / "owner.json") or {}
            owner_pid = int(owner.get("pid") or 0)
            owner_alive = bool(owner_pid)
            if owner_pid:
                try:
                    os.kill(owner_pid, 0)
                except OSError:
                    owner_alive = False
            if owner_alive and age <= 180.0:
                return False
            (self.path / "owner.json").unlink(missing_ok=True)
            self.path.rmdir()
            return True
        except OSError:
            return False

    def __exit__(self, *_exception: object) -> None:
        """Release the acquired mutex or directory lock.

        Args:
            *_exception: Context-manager exception details, intentionally unused.

        Notes:
            Directory removal is retried because sync clients and virus scanners
            may briefly retain Windows-compatible filesystem handles.
        """
        if self.handle is not None:
            kernel32 = ctypes.windll.kernel32
            kernel32.ReleaseMutex(self.handle)
            kernel32.CloseHandle(self.handle)
            self.handle = None
            return
        for attempt in range(12):
            try:
                (self.path / "owner.json").unlink(missing_ok=True)
                self.path.rmdir()
                return
            except OSError:
                time.sleep(0.025 * (attempt + 1))
