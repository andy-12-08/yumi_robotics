"""Placement-target profiles derived from authoritative application config."""

from functools import lru_cache

from manipulation.models import PlacementTargetProfile, Pose3D

from .configuration import load_pick_place_config
from .object_profile import validated_cube_profile


IDENTITY_ROTATION = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)


@lru_cache(maxsize=1)
def validated_placement_target() -> PlacementTargetProfile:
    """Build the sole validated placement target.

    Returns:
        Immutable target profile derived from authoritative runtime config and
        the selected validated object's geometry.
    """
    config = load_pick_place_config()
    object_profile = validated_cube_profile()
    x_m, y_m = config.shared.placement_target_xy_m
    return PlacementTargetProfile(
        target_id="shared_placement_target",
        pose=Pose3D(
            frame="yumi_base",
            position_m=(x_m, y_m, object_profile.dimensions_m[2] * 0.5),
            rotation=IDENTITY_ROTATION,
        ),
        position_tolerance_m=config.shared.verification.placement_tolerance_m,
        marker_half_size_m=object_profile.dimensions_m[0] * 0.5,
        marker_color_rgb=(0.0, 0.8, 0.2),
    )
