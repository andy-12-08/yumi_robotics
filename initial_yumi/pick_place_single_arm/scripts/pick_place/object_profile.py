"""Application object profiles derived from validated runtime configuration."""

from functools import lru_cache

from manipulation.models import RigidObjectProfile

from .configuration import load_pick_place_config


@lru_cache(maxsize=1)
def validated_cube_profile() -> RigidObjectProfile:
    """Build the sole validated object profile.

    Returns:
        Immutable 35 mm blue-cube profile derived from authoritative config.
    """
    cube = load_pick_place_config().shared.cube
    return RigidObjectProfile(
        object_id="pick_cube",
        shape="box",
        dimensions_m=(cube.size_m, cube.size_m, cube.size_m),
        mass_kg=cube.mass_kg,
        color_rgb=cube.color_rgb,
        static_friction=cube.static_friction,
        dynamic_friction=cube.dynamic_friction,
        contact_offset_m=cube.contact_offset_m,
        perception_label="chromatic_blue_box",
    )
