"""Shared factory and lifecycle helpers for arm-specific controller backends."""

import importlib

from controller_lifecycle import release_controller

from .arm_profile import get_arm_profile
from .configuration import load_production_config
from .runtime_state import runtime_state


def load_backend(arm: str):
    """Load an arm-specific view of the shared Isaac controller backend.

    Args:
        arm: Logical arm name, either ``"left"`` or ``"right"``.

    Returns:
        Imported backend module configured for the requested arm.

    Side Effects:
        Records the requested arm in runtime state and reloads a stale backend
        whose API version or active arm does not match the request.
    """
    profile = get_arm_profile(arm)
    runtime_state().requested_backend_arm = profile.name
    backend = importlib.import_module(profile.backend_module)
    if (
        getattr(backend, "PRODUCTION_BACKEND_API_VERSION", 0) != 17
        or getattr(backend, "ARM_NAME", None) != profile.name
    ):
        backend = importlib.reload(backend)
    return backend


def create_controller(arm: str, initial_cube_xy_m, production_run_id=None):
    """Create and register a production controller for one selected arm.

    Args:
        arm: Logical arm name, either ``"left"`` or ``"right"``.
        initial_cube_xy_m: Expected initial cube XY position in metres.
        production_run_id: Optional identifier propagated into run reporting.

    Returns:
        Tuple containing the backend module, initialized controller, and
        immutable arm profile.

    Side Effects:
        Releases any previous controller for the arm and replaces it in the
        process-wide runtime registry.
    """
    profile = get_arm_profile(arm)
    config = load_production_config()
    backend = load_backend(arm)
    backend.PRODUCTION_INITIAL_CUBE_XY = initial_cube_xy_m
    state = runtime_state()
    release_controller(state.controllers.get(profile.name))
    specialization = importlib.import_module("pick_place.isaac.cumotion_controller")
    controller_type = specialization.CumotionPickPlaceController
    if controller_type.__bases__[0] is not backend.ProductionPickPlaceController:
        specialization = importlib.reload(specialization)
        controller_type = specialization.CumotionPickPlaceController
    controller = controller_type()
    if production_run_id is not None:
        controller.production_run_id = str(production_run_id)
        controller.run_id = str(production_run_id)
    controller.production_configuration_name = config.name
    state.controllers[profile.name] = controller
    return backend, controller, profile
