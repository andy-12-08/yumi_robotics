"""Host-side health checks and Windows recovery for Isaac Sim."""

from __future__ import annotations

import csv
import ctypes
import io
import json
import os
import subprocess
import time
from pathlib import Path
from typing import Any


class IsaacMainLoopStalled(TimeoutError):
    """Indicate that Isaac Sim stopped servicing its connector update callback."""


def read_json_if_available(path: Path) -> dict[str, Any] | None:
    """Read a runtime JSON object without failing during concurrent replacement.

    Args:
        path: JSON document that may be absent, locked, or partially replaced.

    Returns:
        A decoded JSON object, or ``None`` when no complete object is available.
    """
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    return payload if isinstance(payload, dict) else None


def callback_age(status: dict[str, Any] | None) -> float | None:
    """Extract the age of Isaac's last connector update callback.

    Args:
        status: Decoded connector status object, or ``None`` when unavailable.

    Returns:
        Callback age in seconds, or ``None`` when missing or nonnumeric.
    """
    value = (status or {}).get("update_callback_age_s")
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def restore_isaac_windows() -> int:
    """Restore minimized top-level windows owned by Isaac Kit processes.

    Returns:
        Number of matching windows passed to the Windows restore operation; zero
        on non-Windows hosts or when no running Kit process can be identified.
    """
    if os.name != "nt":
        return 0
    try:
        listing = subprocess.check_output(
            ["tasklist", "/FI", "IMAGENAME eq kit.exe", "/FO", "CSV", "/NH"],
            text=True,
            timeout=3.0,
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
        kit_pids = {
            int(row[1])
            for row in csv.reader(io.StringIO(listing))
            if len(row) >= 2 and row[1].isdigit()
        }
    except (OSError, subprocess.SubprocessError, csv.Error, ValueError):
        return 0
    if not kit_pids:
        return 0

    user32 = ctypes.windll.user32
    restored: list[int] = []
    callback_type = ctypes.WINFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_void_p)

    @callback_type
    def visit(window_handle: int, _parameter: int) -> bool:
        """Restore one enumerated window when it belongs to Isaac Kit.

        Args:
            window_handle: Native handle supplied by ``EnumWindows``.
            _parameter: Unused callback value supplied by the Windows API.

        Returns:
            ``True`` so Windows continues enumerating remaining windows.
        """
        process_id = ctypes.c_ulong()
        user32.GetWindowThreadProcessId(window_handle, ctypes.byref(process_id))
        if int(process_id.value) in kit_pids:
            user32.ShowWindowAsync(window_handle, 9)
            restored.append(int(window_handle))
        return True

    user32.EnumWindows(visit, 0)
    return len(restored)


def ensure_main_loop(status_path: Path, recovery_s: float = 12.0) -> None:
    """Restore Isaac when its heartbeat is stale and verify callback recovery.

    Args:
        status_path: Connector status document written by Isaac Sim.
        recovery_s: Maximum number of seconds allowed for recovery.

    Raises:
        IsaacMainLoopStalled: If a known heartbeat remains stale after recovery.

    Notes:
        Missing status data is handled by the caller's response timeout because
        a command may be submitted while the connector is atomically replacing
        its status document.
    """
    status = read_json_if_available(status_path)
    age = callback_age(status)
    if age is None:
        return
    if age <= 10.0:
        return
    restored = restore_isaac_windows()
    deadline = time.monotonic() + recovery_s
    while time.monotonic() < deadline:
        time.sleep(0.5)
        age = callback_age(read_json_if_available(status_path))
        if age is not None and age <= 3.0:
            return
    raise IsaacMainLoopStalled(
        f"Isaac main update loop stalled (callback age {age}s); "
        f"restored_windows={restored}. Bring Isaac Sim to the foreground or reload the connector."
    )
