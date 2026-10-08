"""Build the immutable runtime context for one selected YuMi controller."""

from pathlib import Path
from typing import Any

from pydantic import BaseModel, ConfigDict

from project_paths import discover_project_root, resolve_yumi_asset
from pick_place.configuration import PickPlaceConfig, load_pick_place_config
from pick_place.object_profile import validated_cube_profile
from pick_place.target_profile import validated_placement_target
from pick_place.runtime_state import RuntimeState, runtime_state
from pick_place.workspace import load_qualified_workspace, qualified_workspace_bounds_m
from pick_place.isaac.controller_factory import ControllerFactory, ControllerFactoryInputs
from pick_place.isaac.yumi_robot import YumiRobotDefinition


class ControllerContext(BaseModel):
    """Hold controller identity, configuration, paths, geometry, and services."""

    model_config = ConfigDict(frozen=True, arbitrary_types_allowed=True)

    project_root: Path
    runtime_state: RuntimeState
    arm_name: str
    robot_definition: YumiRobotDefinition
    inactive_robot_definition: YumiRobotDefinition
    configuration: PickPlaceConfig
    object_profile: Any
    target_profile: Any
    runtime_dir: Path
    result_dir: Path
    output_path: Path
    ready_output_path: Path
    yumi_urdf_path: Path
    lula_descriptor_path: Path
    lula_tcp_urdf_path: Path
    pickup_workspace_x_m: tuple[float, float]
    pickup_workspace_y_m: tuple[float, float]
    workspace_x_m: tuple[float, float]
    workspace_y_m: tuple[float, float]
    validated_pickup_area: dict[str, Any]
    planner_mode: str
    services: Any


def build_controller_context(source_file: str | Path) -> ControllerContext:
    """Construct one selected arm's complete controller dependency context.

    Args:
        source_file: File used to discover the project root.

    Returns:
        Validated immutable context for controller and planner construction.

    Raises:
        RuntimeError: If no supported arm was selected through runtime state.
    """
    project_root = discover_project_root(source_file)
    state = runtime_state()
    arm_name = str(state.requested_backend_arm or "").lower()
    if arm_name not in ("left", "right"):
        raise RuntimeError(
            "Shared control backend requires an explicit left/right arm selection"
        )
    robot = YumiRobotDefinition.for_arm(arm_name)
    inactive_robot = YumiRobotDefinition.for_arm(
        "right" if arm_name == "left" else "left"
    )
    config = load_pick_place_config()
    object_profile = validated_cube_profile()
    target_profile = validated_placement_target()
    runtime_dir = project_root / ".runtime"
    result_dir = runtime_dir / "results"
    result_dir.mkdir(parents=True, exist_ok=True)
    output_path = result_dir / f"final_autonomous_pick_place_{arm_name}_result.json"
    ready_output_path = result_dir / f"final_autonomous_pick_place_{arm_name}_ready.json"
    yumi_urdf_path = resolve_yumi_asset(
        "yumi_description/urdf/yumi.urdf", project_root=project_root
    )
    descriptor_path = runtime_dir / f"yumi_lula_{arm_name}_arm_descriptor.yaml"
    tcp_urdf_path = runtime_dir / f"yumi_lula_{arm_name}_arm_tcp.urdf"
    qualified = load_qualified_workspace(arm_name)
    pickup_x, pickup_y = qualified_workspace_bounds_m(arm_name)
    place_xy = target_profile.pose.position_m[:2]
    margin = config.shared.collision.planner_transit_margin_m
    workspace_x = (min(pickup_x[0], place_xy[0]) - margin, max(pickup_x[1], place_xy[0]) + margin)
    workspace_y = (min(pickup_y[0], place_xy[1]) - margin, max(pickup_y[1], place_xy[1]) + margin)
    validated_area = {
        "selection_policy": "uniform_random_choice_from_eroded_qualified_workspace_interior",
        "qualified_cell_count": len(qualified.qualified_cells),
        "grid_step_m": qualified.grid_step_m,
        "uniform_sampling_step_m": qualified.uniform_sampling_step_m,
        "workspace_dataset": getattr(config.arms, arm_name).qualified_workspace_dataset,
        "larger_planner_guard_x_range_m": list(pickup_x),
        "larger_planner_guard_y_range_m": list(pickup_y),
    }
    planner_mode = "isaacsim_6_cumotion_graph_hybrid_contact"
    services = ControllerFactory(ControllerFactoryInputs(
        arm_name=arm_name,
        robot_definition=robot,
        config=config,
        object_profile=object_profile,
        target_profile=target_profile,
        runtime_state=state,
        output_path=output_path,
        yumi_urdf_path=yumi_urdf_path,
        lula_descriptor_path=descriptor_path,
        lula_tcp_urdf_path=tcp_urdf_path,
        workspace_x_m=workspace_x,
        workspace_y_m=workspace_y,
        pickup_workspace_x_m=pickup_x,
        pickup_workspace_y_m=pickup_y,
        validated_pickup_area=validated_area,
        planner_mode=planner_mode,
    )).create()
    return ControllerContext(
        project_root=project_root,
        runtime_state=state,
        arm_name=arm_name,
        robot_definition=robot,
        inactive_robot_definition=inactive_robot,
        configuration=config,
        object_profile=object_profile,
        target_profile=target_profile,
        runtime_dir=runtime_dir,
        result_dir=result_dir,
        output_path=output_path,
        ready_output_path=ready_output_path,
        yumi_urdf_path=yumi_urdf_path,
        lula_descriptor_path=descriptor_path,
        lula_tcp_urdf_path=tcp_urdf_path,
        pickup_workspace_x_m=pickup_x,
        pickup_workspace_y_m=pickup_y,
        workspace_x_m=workspace_x,
        workspace_y_m=workspace_y,
        validated_pickup_area=validated_area,
        planner_mode=planner_mode,
        services=services,
    )
