"""Launch automatic YuMi arm selection and one pick-and-place cycle."""

from pick_place.configuration import validate_pick_place_resources
from pick_place.dispatch import launch_random_qualified_cube


if not isinstance(globals().get("CONNECTOR_ARGUMENTS"), dict):
    raise RuntimeError(
        "run_pick_place.py must be submitted through connector/client.py so the "
        "connector can provide CONNECTOR_ARGUMENTS"
    )

validate_pick_place_resources()
CONNECTOR_RESULT = launch_random_qualified_cube()
