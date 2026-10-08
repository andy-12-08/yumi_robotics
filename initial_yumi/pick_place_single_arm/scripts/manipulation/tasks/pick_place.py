"""Robot- and simulator-independent pick-place task specification."""

from typing import Any

from pydantic import Field

from manipulation.models import ContractModel, Pose3D


class PickPlaceTaskRequest(ContractModel):
    """Describe one object transfer independently of its execution backend."""

    object_id: str = Field(min_length=1)
    source_pose: Pose3D
    target_pose: Pose3D
    arm_id: str | None = None
    metadata: dict[str, Any] = Field(default_factory=dict)
