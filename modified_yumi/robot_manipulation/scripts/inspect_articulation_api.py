"""Inspect the installed Isaac articulation runtime API."""
import inspect
from isaacsim.core.prims import Articulation

CONNECTOR_RESULT = {
    "signature": str(inspect.signature(Articulation)),
    "methods": [name for name in dir(Articulation) if "joint" in name.lower() or "position" in name.lower() or name == "initialize"],
    "initialize_signature": str(inspect.signature(Articulation.initialize)),
    "set_joint_positions_signature": str(inspect.signature(Articulation.set_joint_positions)),
    "get_joint_positions_signature": str(inspect.signature(Articulation.get_joint_positions)),
}
