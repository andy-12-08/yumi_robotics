"""Validated data models for host-to-Isaac connector requests."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator


ConnectorAction = Literal["status", "brief", "run_file"]


class ConnectorRequest(BaseModel):
    """Describe one command submitted to the running Isaac connector.

    Attributes:
        project_root: Application root containing scripts and runtime state.
        action: Connector operation to execute.
        script: Project-local Python file required by ``run_file``.
        timeout_s: Maximum lock acquisition and response-wait duration.
        arguments: JSON-compatible values exposed to the submitted script.
    """

    model_config = ConfigDict(arbitrary_types_allowed=True)

    project_root: Path
    action: ConnectorAction
    script: Path | None = None
    timeout_s: float = Field(default=15.0, gt=0.0)
    arguments: dict[str, Any] = Field(default_factory=dict)

    @field_validator("project_root", "script", mode="before")
    @classmethod
    def normalize_paths(cls, value: object) -> object:
        """Expand a request path before model validation.

        Args:
            value: Raw path-like input or ``None`` for an optional path.

        Returns:
            An expanded ``Path`` or the unchanged ``None`` value.
        """
        return Path(value).expanduser() if value is not None else value

    @model_validator(mode="after")
    def require_run_script(self) -> ConnectorRequest:
        """Ensure executable commands identify the script to run.

        Returns:
            The validated request instance.

        Raises:
            ValueError: If ``run_file`` is selected without a script path.
        """
        if self.action == "run_file" and self.script is None:
            raise ValueError("run_file requires a script path")
        return self


class ConnectorPaths(BaseModel):
    """Collect runtime files used by the JSON connector transport.

    Attributes:
        directory: Parent directory shared by host and Isaac processes.
        status: Isaac heartbeat and health document.
        command: Atomic command document watched by Isaac.
        response: Result document written after command execution.
    """

    directory: Path
    status: Path
    command: Path
    response: Path
