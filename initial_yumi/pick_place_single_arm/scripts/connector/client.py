"""Command-line and Python client for the Isaac Sim file connector."""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import uuid
from pathlib import Path
from typing import Any


SCRIPTS_DIR = Path(__file__).resolve().parents[1]
if str(SCRIPTS_DIR) not in sys.path:
    # Direct ``python scripts/connector/client.py`` execution has no package
    # context. Add the application scripts directory once at the CLI boundary.
    sys.path.insert(0, str(SCRIPTS_DIR))

from connector.command_lock import CommandLock
from atomic_json import write_json_atomic
from connector.models import ConnectorPaths, ConnectorRequest
from connector.process_recovery import ensure_main_loop, read_json_if_available
from project_paths import (
    discover_project_root,
    require_within_directory,
    resolve_project_path,
)


def connector_paths(project_root: Path) -> ConnectorPaths:
    """Build the filesystem contract shared by the host and Isaac processes.

    Args:
        project_root: Application root containing the ``.runtime`` directory.

    Returns:
        Validated paths for the connector directory and its three JSON files.

    Environment:
        ``ISAAC_CONNECTOR_DIR`` overrides the default runtime directory.
    """
    override = os.environ.get("ISAAC_CONNECTOR_DIR")
    directory = (
        Path(override).expanduser().resolve()
        if override
        else project_root / ".runtime" / "connector"
    )
    return ConnectorPaths(
        directory=directory,
        status=directory / "isaac_connector_status.json",
        command=directory / "isaac_connector_command.json",
        response=directory / "isaac_connector_response.json",
    )


def resolve_submitted_script(script: Path | None, project_root: Path) -> Path | None:
    """Resolve a CLI script path while preventing project-directory escape.

    Relative paths may refer to either the terminal working directory or the
    application root. Absolute paths must remain inside the application root.

    Args:
        script: User-supplied path, or ``None`` for non-execution commands.
        project_root: Validated application root.

    Returns:
        A validated absolute script path, or ``None``.

    Raises:
        ProjectPathError: If the path does not exist or escapes ``project_root``.
    """
    if script is None:
        return None
    if script.is_absolute():
        candidate = script
    else:
        working_directory_candidate = script.resolve()
        candidate = (
            working_directory_candidate
            if working_directory_candidate.is_file()
            else resolve_project_path(
                script,
                project_root=project_root,
                description="submitted script",
                must_exist=True,
            )
        )
    return require_within_directory(
        candidate,
        directory=project_root,
        description="submitted script",
        must_exist=True,
    )


def _write_command(path: Path, payload: dict[str, Any], timeout_s: float) -> None:
    """Atomically publish a command without exposing partial JSON.

    Args:
        path: Destination command-file path watched by Isaac Sim.
        payload: JSON-compatible command containing a unique ``id`` field.
        timeout_s: Overall request timeout used to bound replacement retries.

    Raises:
        OSError: If the temporary file cannot be written or replaced.
        KeyError: If ``payload`` does not contain a command identifier.
    """
    if "id" not in payload:
        raise KeyError("Connector command requires an 'id' field")
    write_json_atomic(
        path,
        payload,
        replace_timeout_s=min(3.0, timeout_s),
        retry_interval_s=0.05,
    )


def _wait_for_response(
    paths: ConnectorPaths,
    command_id: str,
    timeout_s: float,
) -> dict[str, Any]:
    """Poll until Isaac publishes the response for one command.

    Args:
        paths: Runtime paths shared with the active connector.
        command_id: Unique identifier written in the submitted command.
        timeout_s: Maximum number of seconds to wait for a matching response.

    Returns:
        The first valid response whose ``id`` equals ``command_id``.

    Raises:
        ConnectionError: If no connector status exists when the wait expires.
        IsaacMainLoopStalled: If Isaac's update callback stops progressing.
        TimeoutError: If Isaac remains healthy but does not answer in time.
    """
    deadline = time.monotonic() + timeout_s
    next_health_check = time.monotonic()
    while time.monotonic() < deadline:
        response = read_json_if_available(paths.response)
        if response is not None and response.get("id") == command_id:
            return response
        now = time.monotonic()
        if now >= next_health_check:
            ensure_main_loop(paths.status)
            next_health_check = now + 2.0
        time.sleep(0.1)
    if not paths.status.is_file():
        raise ConnectionError(
            "Isaac connector status is unavailable; load isaac_connector.py "
            "in the Isaac Sim Script Editor first"
        )
    raise TimeoutError(
        "Isaac connector did not respond before the configured timeout"
    )


def _send_locked(request: ConnectorRequest, paths: ConnectorPaths) -> dict[str, Any]:
    """Publish one request while the caller owns the command-slot lock.

    Args:
        request: Validated action, optional script, arguments, and timeout.
        paths: Shared runtime files used to exchange the command and response.

    Returns:
        The response correlated with the generated command identifier.

    Raises:
        IsaacMainLoopStalled: If Isaac's update callback is unresponsive.
        OSError: If the command cannot be written atomically.
        TimeoutError: If the connector does not respond before the deadline.
    """
    ensure_main_loop(paths.status)
    command_id = f"host-{int(time.time() * 1000)}-{uuid.uuid4().hex[:8]}"
    payload: dict[str, Any] = {"id": command_id, "action": request.action}
    if request.script is not None:
        payload["path"] = str(request.script.resolve())
    if request.arguments:
        payload["arguments"] = request.arguments
    _write_command(paths.command, payload, request.timeout_s)
    return _wait_for_response(paths, command_id, request.timeout_s)


def send(request: ConnectorRequest) -> dict[str, Any]:
    """Submit one validated request to the running Isaac connector.

    Args:
        request: Connector action, paths, timeout, and optional script arguments.

    Returns:
        Connector response correlated with the generated command identifier.

    Raises:
        ProjectPathError: If ``request.project_root`` is not an application root.
        TimeoutError: If the command slot or connector response times out.
        IsaacMainLoopStalled: If the running Isaac application stops updating.
    """
    project_root = discover_project_root(explicit_root=request.project_root)
    normalized = request.model_copy(update={"project_root": project_root})
    paths = connector_paths(project_root)
    paths.directory.mkdir(parents=True, exist_ok=True)
    lock_path = paths.directory / ".isaac_connector_command.lock"
    with CommandLock(lock_path, normalized.timeout_s):
        return _send_locked(normalized, paths)


def format_response(
    response: dict[str, Any],
    action: str,
    script: Path | None,
    verbose: bool,
) -> dict[str, Any]:
    """Convert a raw connector response into stable CLI output.

    Args:
        response: Raw response produced by the connector inside Isaac Sim.
        action: Command whose response is being formatted.
        script: Resolved submitted script, when ``action`` is ``run_file``.
        verbose: Return the raw response when true; otherwise return a summary.

    Returns:
        A JSON-compatible response containing only user-relevant fields unless
        verbose output was requested.
    """
    if verbose:
        return response
    if action != "run_file":
        brief = response.get("brief") or {}
        output = {
            "ok": bool(response.get("ok")),
            "stage": brief.get("stage"),
            "prim_count": brief.get("prim_count"),
        }
        if not response.get("ok"):
            output["error"] = response.get("error")
        return output

    task = response.get("task") or {}
    result = task.get("result") or {}
    submission = result.get("submission")
    output: dict[str, Any] = {
        "ok": bool(response.get("ok")),
        "message": (
            "Script submitted to Isaac Sim"
            if response.get("ok")
            else "Script submission failed"
        ),
        "script": task.get("path") or (str(script) if script else None),
    }
    if isinstance(submission, dict):
        output["message"] = submission.get("message", output["message"])
        if submission.get("arm") is not None:
            output["arm"] = submission["arm"]
        if submission.get("initial_cube_xy_m") is not None:
            output["initial_cube_xy_m"] = submission["initial_cube_xy_m"]
    elif submission is not None:
        output["ok"] = False
        output["message"] = "Connector returned an unsupported submission payload"
        output["error"] = f"expected object, received {type(submission).__name__}"
    if not output["ok"] and "error" not in output:
        output["error"] = (
            response.get("error")
            or task.get("error")
            or result.get("error")
            or (
                submission.get("message")
                if isinstance(submission, dict)
                else None
            )
        )
    return output


def build_parser() -> argparse.ArgumentParser:
    """Create the command-line parser for connector operations.

    Returns:
        Parser supporting status queries and project-local script submission.
    """
    parser = argparse.ArgumentParser(
        description="Submit commands to the connector running inside Isaac Sim."
    )
    parser.add_argument("action", choices=("status", "brief", "run_file"))
    parser.add_argument(
        "--project-root",
        type=Path,
        help="application root; normally discovered from this script",
    )
    parser.add_argument("--script", type=Path)
    parser.add_argument("--timeout", type=float, default=15.0)
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="print the complete connector response and USD scene summary",
    )
    return parser


def main() -> None:
    """Execute the host-side connector command-line workflow.

    The function discovers the project, validates the requested script, sends
    one command, prints JSON, and exits with a status matching connector success.

    Raises:
        SystemExit: Always, using zero for success and one for connector failure.
    """
    args = build_parser().parse_args()
    project_root = discover_project_root(__file__, explicit_root=args.project_root)
    script = resolve_submitted_script(args.script, project_root)
    request = ConnectorRequest(
        project_root=project_root,
        action=args.action,
        script=script,
        timeout_s=args.timeout,
        arguments={},
    )
    response = send(request)
    print(json.dumps(format_response(response, args.action, script, args.verbose), indent=2))
    raise SystemExit(0 if response.get("ok") else 1)


if __name__ == "__main__":
    main()
