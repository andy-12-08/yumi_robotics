import builtins
import json
import omni.timeline

task = getattr(builtins, "_real_reference_rim_lift", None)
launch = getattr(builtins, "_real_reference_launch_task", None)

state = {
    "timeline_playing": omni.timeline.get_timeline_interface().is_playing(),
    "launch_exists": launch is not None,
    "launch_done": None if launch is None else launch.done(),
    "runner_exists": task is not None,
}
if task is not None:
    state.update({
        "phase": task.phase,
        "frame": task.frame,
        "tick": task.tick,
        "done": task.done,
        "joints_deg": task.joints().tolist(),
        "object_center_m": task.center().tolist(),
        "contact_pose": None if task.contact_pose is None else task.contact_pose.tolist(),
        "bilateral_contact": task.bilateral,
        "gripper_positions_m": task.gripper_positions(),
    })

CONNECTOR_RESULT = state
