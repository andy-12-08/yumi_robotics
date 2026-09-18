"""Dependency-neutral atomic JSON persistence for host and Isaac processes."""

import json
import os
import time
from pathlib import Path
from typing import Any


def write_json_atomic(
    path: Path,
    payload: Any,
    replace_timeout_s: float = 0.0,
    retry_interval_s: float = 0.05,
) -> None:
    """Replace a JSON document atomically with bounded lock retries.

    Args:
        path: Destination JSON path.
        payload: JSON-compatible value to serialize.
        replace_timeout_s: Time allowed for transient replacement failures.
        retry_interval_s: Delay between replacement attempts.

    Raises:
        OSError: If writing or replacement fails beyond the retry deadline.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.{time.time_ns()}.tmp")
    deadline = time.monotonic() + max(0.0, replace_timeout_s)
    try:
        temporary.write_text(
            json.dumps(payload, indent=2, default=str), encoding="utf-8"
        )
        while True:
            try:
                os.replace(temporary, path)
                return
            except OSError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(max(0.0, retry_interval_s))
    finally:
        temporary.unlink(missing_ok=True)
