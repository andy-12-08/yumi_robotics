"""Own replacement and activation of one arm controller in Isaac Sim."""

import importlib
from typing import Any, Literal

from controller_lifecycle import release_controller


def activate_selected_controller(
    runtime_state: Any,
    arm_name: Literal["left", "right"],
) -> Any:
    """Replace stale controllers and prepare the selected arm.

    Args:
        runtime_state: Persistent Isaac process state owning controllers.
        arm_name: Arm selected by the automatic dispatcher.

    Returns:
        Prepared cuMotion pick-and-place controller.
    """
    opposite_arm = "right" if arm_name == "left" else "left"
    release_controller(runtime_state.controllers.get(opposite_arm))
    release_controller(runtime_state.controllers.get(arm_name))
    controller_type = importlib.import_module(
        "pick_place.isaac.cumotion_controller"
    ).CumotionPickPlaceController
    controller = controller_type()
    runtime_state.controllers[arm_name] = controller
    controller.prepare()
    return controller
