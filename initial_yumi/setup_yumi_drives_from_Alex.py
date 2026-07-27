"""Post-import setup for the YuMi USD: PD drive gains + equilibrium start pose.

Context: URDF has no way to express drive gains or an initial pose, so after
importing yumi_clean.urdf with the Isaac Sim URDF importer this script patches
the resulting USD directly on disk. The yumi_v3.usd in this package already
has all of this baked in — you only need this script if you re-import from
the URDF yourself, or want to change the gains/pose.

Usage (only needs usd-core, no Isaac Sim running):

    pip install usd-core
    python setup_yumi_drives.py /path/to/yumi_v3.usd

What it does per arm joint:
  1. Applies UsdPhysics.DriveAPI with stiffness/damping/maxForce.
     Drive type is "acceleration" (mass-normalized gains) — behaves the same
     regardless of link inertia, which is the usual choice in Isaac Sim.
  2. Sets the drive target to the equilibrium pose. NOTE: Isaac Sim stores
     angular drive targets/states in DEGREES.
  3. Sets state:angular:physics:position to the SAME pose, so the robot
     SPAWNS there instead of at 0 rad.

Why bake a pose at all: at the URDF default (0 rad on every joint) the two
arms spawn interpenetrating. On Play, PhysX tries to resolve that collision
and the robot jumps violently / goes unstable. The pose below (arms forward,
roughly symmetric — read off the Physics Inspector after posing the robot
into a collision-free config) fixes that: baked as both drive target AND
initial state, the robot starts settled with zero drive error.

Gains: starting point sanity-checked against the IRB 14000 product spec
(3HAC052982 — <80 W total motor power, 180 deg/s shoulder / 400 deg/s wrist
axes), then hand-tuned in sim until position control was stiff but stable.
Not a system identification — tune for your use case.
"""
import sys
from pxr import Usd, UsdPhysics, Sdf

USD_PATH = sys.argv[1] if len(sys.argv) > 1 else "yumi_v3.usd"
ROBOT_PRIM = "/yumi"          # articulation root; joints live at /yumi/joints/*

# Equilibrium pose in DEGREES (from Physics Inspector).
POSE_DEG = {
    # Left arm
    "yumi_joint_1_l":    0.0,
    "yumi_joint_2_l": -130.0,
    "yumi_joint_7_l":  135.0,
    "yumi_joint_3_l":   30.0,
    "yumi_joint_4_l":    0.0,
    "yumi_joint_5_l":   40.0,
    "yumi_joint_6_l":    0.0,
    # Right arm
    "yumi_joint_1_r":    0.76,
    "yumi_joint_2_r": -131.53,
    "yumi_joint_7_r": -139.69,
    "yumi_joint_3_r":   29.13,
    "yumi_joint_4_r":   -0.03,
    "yumi_joint_5_r":   35.15,
    "yumi_joint_6_r":    5.85,
}

# Drive gains. Arm joints share one set; grippers (prismatic) another.
ARM_GAINS     = dict(stiffness=5000.0, damping=200.0, max_force=87.0)
GRIPPER_GAINS = dict(stiffness=2000.0, damping=100.0, max_force=20.0)

# Gripper fingers: <name> is the driven joint, <name>_m its mirror. The
# mirror uses a plain force drive so the pair doesn't fight itself.
GRIPPERS = ["gripper_l_joint", "gripper_l_joint_m",
            "gripper_r_joint", "gripper_r_joint_m"]


def apply_drive(prim, axis, gains, drive_type, target):
    drive = UsdPhysics.DriveAPI.Apply(prim, axis)
    drive.CreateTypeAttr(drive_type)
    drive.CreateStiffnessAttr(gains["stiffness"])
    drive.CreateDampingAttr(gains["damping"])
    drive.CreateMaxForceAttr(gains["max_force"])
    drive.CreateTargetPositionAttr(target)
    drive.CreateTargetVelocityAttr(0.0)


stage = Usd.Stage.Open(USD_PATH)
if stage is None:
    sys.exit(f"Could not open {USD_PATH}")

# --- Arm joints: acceleration drive + initial state -------------------------
for name, deg in POSE_DEG.items():
    prim = stage.GetPrimAtPath(f"{ROBOT_PRIM}/joints/{name}")
    if not prim.IsValid():
        print(f"SKIP (not found): {name}")
        continue

    apply_drive(prim, "angular", ARM_GAINS, "acceleration", deg)

    # Initial joint state — robot spawns HERE, not at 0 rad
    prim.CreateAttribute("state:angular:physics:position",
                         Sdf.ValueTypeNames.Float).Set(deg)
    prim.CreateAttribute("state:angular:physics:velocity",
                         Sdf.ValueTypeNames.Float).Set(0.0)
    print(f"  OK {name:20s} target/state = {deg:8.2f} deg")

# --- Gripper joints: linear drive, closed at 0 -------------------------------
for name in GRIPPERS:
    prim = stage.GetPrimAtPath(f"{ROBOT_PRIM}/joints/{name}")
    if not prim.IsValid():
        print(f"SKIP (not found): {name}")
        continue
    drive_type = "force" if name.endswith("_m") else "acceleration"
    apply_drive(prim, "linear", GRIPPER_GAINS, drive_type, 0.0)
    print(f"  OK {name:20s} linear ({drive_type})")

stage.Save()
print(f"\nSaved: {USD_PATH}")
print("Open in Isaac Sim and press Play — robot starts at the equilibrium pose.")
