"""Open the known-good stage whose chip is at its initial pose."""
from pathlib import Path
import omni.usd

project = Path(__file__).resolve().parents[1]
stage_path = project.parent / "saved_stages" / "current_stage_chip_at_initial_pose.usd"
opened = omni.usd.get_context().open_stage(str(stage_path))
CONNECTOR_RESULT = {"accepted": bool(opened), "stage": str(stage_path)}
