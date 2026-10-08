"""Independent backend-neutral example using only manipulation contracts."""

from __future__ import annotations

import sys
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from manipulation.capabilities import CapabilitySelector, WorkspaceCapability
from manipulation.models import Pose3D
from manipulation.tasks import (
    PickPlaceProgress,
    PickPlaceTaskOrchestrator,
    PickPlaceTaskRequest,
)


IDENTITY_ROTATION = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)


class ExampleCapabilityProvider:
    """Provide capabilities for two fictional non-YuMi manipulators."""

    def capabilities(self) -> tuple[WorkspaceCapability, ...]:
        """Return the example manipulators and their qualified task points.

        Returns:
            Capabilities named without any left/right arm convention.
        """
        return (
            WorkspaceCapability(
                executor_id="table_gantry",
                qualified_points_xy_m=((0.10, 0.10), (0.20, 0.10)),
                anchor_xy_m=(0.10, 0.10),
            ),
            WorkspaceCapability(
                executor_id="mobile_manipulator",
                qualified_points_xy_m=((0.80, 0.70), (0.90, 0.70)),
                anchor_xy_m=(0.90, 0.70),
            ),
        )


def build_example() -> tuple[PickPlaceTaskRequest, str]:
    """Build and dispatch a backend-neutral pick-place request.

    Returns:
        Validated task request and selected fictional executor identifier.
    """
    source_xy = (0.80, 0.70)
    selected, _ = CapabilitySelector(
        ExampleCapabilityProvider(), tolerance_m=0.02
    ).select(source_xy)
    request = PickPlaceTaskRequest(
        object_id="demo_part",
        source_pose=Pose3D(
            frame="workcell",
            position_m=(source_xy[0], source_xy[1], 0.03),
            rotation=IDENTITY_ROTATION,
        ),
        target_pose=Pose3D(
            frame="workcell",
            position_m=(0.50, 0.50, 0.03),
            rotation=IDENTITY_ROTATION,
        ),
        arm_id=selected,
    )
    orchestrator = PickPlaceTaskOrchestrator()
    transition = orchestrator.next_transition(
        PickPlaceProgress(
            running=True,
            was_running=True,
            ready_for_run=True,
            started=False,
            done=False,
            recovery_active=False,
            frame=0,
            attempt=0,
            runtime_allowed=True,
        )
    )
    if transition.step != "start_perception":
        raise RuntimeError("example orchestrator did not request task startup")
    return request, selected


if __name__ == "__main__":
    task, executor = build_example()
    print(f"{executor}: {task.object_id}")
