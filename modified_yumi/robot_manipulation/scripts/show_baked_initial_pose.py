"""Show the validated baked YuMi pose without starting the task."""
from bimanual.control import DualArmDriveController
from bimanual.runtime import active_stage

left = [-68.99706700790593, -49.24476432685614, 100.44431816592603,
        26.161198528468702, -241.1598174143343, 40.94432008951106,
        -49.01909989650137]
right = [89.45527292524095, -44.40157155873543, -127.11668277250403,
         13.882120660690447, 221.740842831705, 45.3408386205926,
         -18.909687067088687]

controller = DualArmDriveController(active_stage())
controller.command_arm("l", left, synchronize_state=True)
controller.command_arm("r", right, synchronize_state=True)
controller.command_gripper("l", 0.025, 200.0)
controller.command_gripper("r", 0.025, 200.0)
CONNECTOR_RESULT = {"accepted": True, "left_baked_deg": left, "right_baked_deg": right}
