# Final Autonomous YuMi Robot Manual

## Purpose of This Manual

This manual documents the final autonomous YuMi pick-and-place robot implemented in:

```text
scripts/final_autonomous_pick_place.py
```

It is written to be self-contained. A beginner should be able to read it and understand not only how to run the final script, but also why the system is designed the way it is, what each robotics concept means, and how the simulation choices relate to a real physical robot.

The final autonomous robot is the last stage of a staged Isaac Sim development process. The system starts from a simulated ABB YuMi robot, creates a physical cube, perceives the cube position from the live scene, plans a motion to grasp it, closes the gripper, lifts and transports the cube, releases it at a target location, verifies success, and retries if the physical interaction fails.

This is a simulation autonomy project. It is a valid robotics simulation workflow, but it is not yet a certified real-robot deployment package. A real robot would require calibration, real sensor integration, controller safety limits, emergency stop handling, hardware trials, and much stricter validation.

## How to Read This Manual

This manual is intentionally long. It is designed to work both as a project manual and as a beginner robotics teaching document.

If you only want to run the robot, read:

- "Repository Files That Matter"
- "How to Run the Final Autonomous Robot"
- "Working With the Isaac Sim User Interface"
- "Practical Debugging Guide"

If you want to understand the robotics concepts, read:

- "Key Beginner Concepts"
- "Physics Setup"
- "Perception"
- "Motion Planning"
- "Forward Kinematics"
- "Inverse Kinematics"
- "Damped Least Squares IK"
- "Task Phases"
- "Retry Logic"

If you want to understand the implementation deeply, read:

- "Deep Implementation Walkthrough"
- "Algorithm Summary in Pseudocode"
- "The Sense-Plan-Act-Verify-Recover Loop"
- "How the Manual's Concepts Map to Code"

If you want to write a report or thesis section, read:

- "Documentation Statement for Reports"
- "Suggested Report Abstract"
- "Suggested Methodology Section"
- "Suggested Results Section"
- "Suggested Limitations Section"
- "Suggested Conclusion"

If you are debugging in Isaac Sim, read:

- "Working With the Isaac Sim User Interface"
- "UI-Based Debugging Lab"
- "UI Panels and Their Robotics Meaning"

## Executive Summary

The final autonomous robot performs a physical pick-and-place task in Isaac Sim.

It does the following:

1. Locates the project root and required YuMi URDF.
2. Creates runtime Lula IK files in `.runtime/`.
3. Prepares physics for the cube, ground, and gripper fingers.
4. Randomizes the cube start position inside a validated pickup area.
5. Reads the cube position from the live USD scene.
6. Converts the perceived cube position into TCP targets.
7. Solves inverse kinematics for approach, pick, lift, transport, and place poses.
8. Runs a frame-by-frame state machine when the Isaac timeline is playing.
9. Uses physical gripper contact, not kinematic attachment, to carry the cube.
10. Checks grasp quality, lift success, drop conditions, placement accuracy, and gripper clearance.
11. Replans and retries when failures are detected.
12. Writes result JSON after completion.

The core robotics ideas are:

- A robot must know where the object is.
- It must convert object coordinates into target poses for the hand or tool.
- It must solve joint angles that place the tool at those targets.
- It must interact with the object through physics, contact, friction, and force.
- It must verify the result rather than assuming the motion succeeded.
- It must recover when physics does something unexpected.

## Repository Files That Matter

The final autonomous script is:

```text
scripts/final_autonomous_pick_place.py
```

The robot model and source URDF are under:

```text
yumi/yumi_description/urdf/yumi.urdf
```

The final script generates runtime Lula files under:

```text
.runtime/
```

The `.runtime/` directory is intentionally ignored by Git. These files are generated from tracked source files, so another user cloning the repository does not need them precommitted.

The result files are generated at runtime:

```text
final_autonomous_pick_place_ready.json
final_autonomous_pick_place_result.json
```

They are not required before running the script. They are outputs.

## How to Run the Final Autonomous Robot

Open the YuMi Isaac Sim stage first. The stage must contain the robot at `/yumi`.

Then open Isaac Sim Script Editor and run:

```python
exec(open("scripts/final_autonomous_pick_place.py", "r", encoding="utf-8").read())
```

After the script prepares the scene, press Play in Isaac Sim.

The script is designed around the Isaac timeline. Running the script prepares the robot, cube, target markers, physics material, planner, and update callback. Pressing Play starts the actual frame-by-frame behavior.

When the task finishes, inspect:

```text
final_autonomous_pick_place_result.json
```

The most important fields are:

```text
passed
failure_reason
initial_cube_xy
final_cube_center
final_place_xy_error_m
attempts_used
planner
planner_details
samples
```

## Working With the Isaac Sim User Interface

This project is script-driven, but Isaac Sim's UI is still very important. The UI lets you open the stage, run the script, press Play and Stop, inspect the robot and cube, view transforms, check physics settings, watch the task, and debug failures visually.

The following instructions assume you are using Isaac Sim with the standard layout. Menu names can vary slightly between Isaac Sim versions, but the workflow is the same.

### Opening the YuMi Stage

1. Launch Isaac Sim.
2. Use the top menu:

```text
File > Open
```

3. Navigate to the project folder.
4. Open the YuMi stage file you are using for this project.
5. Wait for the stage to finish loading.

After loading, the Stage panel should contain a robot prim:

```text
/yumi
```

Why this matters:

The final script checks for `/yumi`. If the stage does not contain `/yumi`, the script raises an error because there is no robot to control.

### Opening the Script Editor

To run the final script from the UI:

1. Go to:

```text
Window > Script Editor
```

2. A Script Editor panel opens.
3. Paste:

```python
exec(open("scripts/final_autonomous_pick_place.py", "r", encoding="utf-8").read())
```

4. Click the Run button in the Script Editor, or press:

```text
Ctrl + Enter
```

What happens after running:

- The script prepares physics.
- The cube is created.
- The target marker is created.
- The perceived cube marker is created.
- The robot moves to ready configuration.
- The result-ready JSON is written.
- The script waits for you to press Play.

### Pressing Play

The actual pick-and-place motion starts when the Isaac timeline plays.

Use the timeline controls at the bottom of the Isaac UI:

1. Find the Play button.
2. Click Play.
3. Watch the robot execute the task.

The Play button starts the physics simulation and update callbacks. The script's `on_update()` function runs during timeline updates.

Why Play is required:

Running the script only prepares the controller. The controller is designed to act while physics is running. The Play button starts that physics/update loop.

### Pressing Stop and Replaying

When you press Stop:

1. The Isaac timeline stops.
2. The script detects that playback stopped.
3. The script resets the scene for the next play cycle.
4. A new cube position is selected inside the random range.

Then you can press Play again.

Important note:

The random range is narrow, about 4 mm by 4 mm, so the cube may look like it is in the same place even when its numeric XY position changed.

### Where to See the Cube

The cube is created at:

```text
/World/Hold_Test_Cube_35mm
```

In the UI:

1. Open the Stage panel.
2. Expand:

```text
/World
```

3. Look for:

```text
Hold_Test_Cube_35mm
```

4. Click it.

After clicking the cube, the viewport should highlight it, and the Property panel should show its transform and physics properties.

### How to Inspect the Cube Transform in the UI

1. Click the cube in the Stage panel:

```text
/World/Hold_Test_Cube_35mm
```

2. Open the Properties panel.
3. Look for Transform or Xform properties.
4. Inspect Translate values.

The translate values correspond to the cube's position.

Expected approximate start values:

```text
x: 0.330 to 0.334
y: -0.190 to -0.186
z: about 0.0175
```

Why this is useful:

If you do not visually notice randomization, the transform values show the exact numeric position.

### How to See the Place Target Marker

The place target marker is:

```text
/World/Final_Place_Target
```

In the Stage panel:

1. Expand `/World`.
2. Click `Final_Place_Target`.
3. Look for a green square marker in the viewport.

This marker shows where the cube should end.

### How to See the Perceived Cube Marker

The perceived cube marker is:

```text
/World/Final_Perceived_Cube_Target
```

This marker shows where the robot thinks the cube is when planning.

Why this is important:

In robotics, it is useful to visualize the robot's belief. If the perceived marker is not on the cube, the robot is planning from bad information.

In this project, perception comes from the USD transform, so the marker should align with the cube's position.

### How to Inspect Robot Joints in the UI

The robot joints are under:

```text
/yumi/joints
```

To inspect them:

1. Open the Stage panel.
2. Expand:

```text
/yumi
```

3. Expand:

```text
joints
```

4. Click a joint such as:

```text
yumi_joint_1_r
```

5. In the Properties panel, look for drive or physics properties.

The script writes attributes such as:

```text
drive:angular:physics:targetPosition
drive:angular:physics:stiffness
drive:angular:physics:damping
drive:angular:physics:maxForce
```

These values tell Isaac's physics engine how to drive the joint.

### How to Inspect Gripper Joints

The gripper joints are:

```text
/yumi/joints/gripper_r_joint
/yumi/joints/gripper_r_joint_m
```

Click each in the Stage panel and inspect the Properties panel.

During the task, the target position changes:

- open during approach,
- closing during grasp,
- closed during lift and transport,
- partially open during release,
- fully open after retreat.

### How to Inspect Physics on the Cube

Click:

```text
/World/Hold_Test_Cube_35mm
```

In the Properties panel, look for physics-related sections:

- Collision.
- Rigid Body.
- Mass.
- PhysX collision settings.
- PhysX rigid body settings.

The script applies:

```python
UsdPhysics.CollisionAPI.Apply(prim)
UsdPhysics.RigidBodyAPI.Apply(prim)
UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(CUBE_MASS)
```

UI meaning:

The cube should be a physical object, not just a visual mesh.

### How to Inspect the Physics Material

The physics material is:

```text
/World/yumi_gripper_hold_physics_material
```

To inspect:

1. In the Stage panel, expand `/World`.
2. Click `yumi_gripper_hold_physics_material`.
3. In Properties, inspect friction and restitution values.

Expected values:

```text
static friction: 80.0
dynamic friction: 60.0
restitution: 0.0
```

Why this is useful:

If the cube slips constantly, checking whether the correct material is present and bound is a good first debugging step.

### How to Inspect Finger Colliders

The finger colliders are:

```text
/yumi/gripper_r_finger_l/collisions/finger/node_STL_BINARY_
/yumi/gripper_r_finger_r/collisions/finger/node_STL_BINARY_
```

In the UI:

1. Expand `/yumi`.
2. Expand the gripper finger links.
3. Open the collision children.
4. Click the collider prims.
5. Inspect collision approximation and contact offset.

Expected setting:

```text
physics:approximation = convexHull
physxCollision:contactOffset = 0.004
physxCollision:restOffset = 0.0
```

Why:

The cube is held by collision between the fingers and the cube. If finger colliders are disabled or poorly configured, physical grasping will fail.

### How to Use the Viewport While Debugging

Use the viewport to watch:

- whether the gripper approaches from above,
- whether it hits the cube before closing,
- whether the cube is centered between fingers,
- whether the cube rises during lift,
- whether the cube slips during transport,
- whether the cube lands near the green target marker,
- whether the gripper clears the cube after release.

Useful viewport actions:

- Orbit around the robot to see the gripper side view.
- Zoom in on the cube before grasp.
- Switch to a top view to inspect XY placement.
- Pause or stop and inspect object transforms.

Why top view is useful:

The final placement tolerance is in XY. A top view makes it easier to see whether the cube center is near the target marker.

### How to Read Isaac Logs

Isaac logs messages from `carb.log_info()` and `carb.log_warn()`.

To view logs:

1. Open the Console or Log window from the Isaac UI.
2. Look for messages containing:

```text
Final autonomous pick-place
```

Useful log messages include:

- ready payload,
- planner fallback warnings,
- IK failure warnings,
- final result JSON.

Why logs matter:

The UI shows what happened visually. Logs explain what the script thought happened.

### How to Use the Properties Panel After a Failure

If the robot fails:

1. Stop the timeline.
2. Click the cube.
3. Record cube translate values.
4. Click the gripper fingers.
5. Check whether the cube is near the gripper.
6. Click the target marker.
7. Compare cube XY to target XY.

This lets you determine whether the failure was:

- a missed grasp,
- a slip during lift,
- a drop during transport,
- a bad release,
- a final placement error.

### How to Manually Confirm Randomization

Because the cube's random range is small, use the UI transform values:

1. Run the final script.
2. Before pressing Play, click the cube.
3. Note Translate X and Y.
4. Press Play, let it run or stop it.
5. Press Stop.
6. Click the cube again.
7. Note Translate X and Y again.

The numbers should vary within:

```text
x: 0.330 to 0.334
y: -0.190 to -0.186
```

### How to Check If the Script Is Ready

After running the script but before pressing Play, the UI should show:

- robot in ready pose,
- cube on the table,
- green place marker,
- orange/yellow perceived cube marker,
- gripper open.

The project folder should also contain:

```text
final_autonomous_pick_place_ready.json
```

This file confirms that the script prepared the scene.

### How to Restart Cleanly From the UI

If the simulation gets confusing:

1. Press Stop.
2. Wait a moment.
3. Run the final script again from Script Editor.
4. Press Play.

If the stage itself becomes corrupted or cluttered:

1. Stop the timeline.
2. Reopen the stage from:

```text
File > Open
```

3. Run the script again.

### What Can Be Done With UI vs Code

Some tasks are better done in the UI:

- Opening the stage.
- Pressing Play and Stop.
- Inspecting object positions.
- Viewing the robot motion.
- Checking whether the cube is visible.
- Inspecting USD prim properties.
- Looking at collision and rigid body attributes.
- Watching whether the gripper physically touches the cube.

Some tasks are better done in code:

- Randomizing cube position.
- Creating repeatable physics settings.
- Solving IK.
- Running state-machine motion.
- Checking pass/fail thresholds.
- Logging results.
- Running many trials.

Why use both:

Robotics development is visual and numerical. The UI helps you see physical behavior. Code makes behavior repeatable and measurable.

## The Development Path From Stage 1 to Final Autonomy

A good robot simulation is normally built in stages. This project followed that engineering pattern.

### Stage 1: Asset and Collision Setup

The first problem in simulation is not autonomy. It is whether the robot and environment are physically usable.

Stage 1 focuses on:

- Loading the YuMi model.
- Ensuring links, joints, and meshes exist.
- Ensuring collision geometry is present.
- Making sure Isaac Sim can simulate contact between objects.
- Checking that the robot, gripper, table, and cube are represented in a physically meaningful way.

Why this matters:

A robot cannot pick up an object in simulation if the object has no collision, if the gripper fingers have poor collision shapes, or if the robot links are not driven correctly. In real robotics, this is like verifying the mechanical hardware and CAD model before writing control software.

### Stage 2: Gripper Hold and Contact Validation

Stage 2 tests whether the gripper can physically hold the cube.

This stage is about contact mechanics:

- The cube must be a rigid body.
- The gripper fingers must collide with the cube.
- Friction must be high enough to prevent slipping.
- The gripper closing target must create a stable hold without exploding the physics simulation.

Why this matters:

Picking is not just moving the gripper to a point. The gripper must apply enough normal force, and friction must convert that normal force into resistance against gravity and acceleration. If contact is unstable, the cube drops even if the motion plan is correct.

### Stage 3: Joint-Space Motion Replay

Stage 3 validates that the robot can move through selected joint configurations while holding the cube.

"Joint space" means the robot is commanded by joint angles. For a 7-joint YuMi arm, a pose is a list of 7 angles. Instead of saying "move the hand to x=0.34, y=-0.10", joint-space control says "set joint 1 to this angle, joint 2 to this angle, and so on."

Why this matters:

Joint-space replay is simpler than full autonomy. It helps confirm that:

- The drives work.
- The robot can move smoothly.
- The cube does not immediately slip during motion.
- The chosen arm postures are physically feasible.

### Stage 4: Full Scripted Pick-and-Place

Stage 4 connects the basic motions into a full pick-and-place sequence.

The cube starts at a known location. The robot uses a planned sequence:

1. Open gripper.
2. Move above cube.
3. Descend.
4. Close gripper.
5. Lift.
6. Transport.
7. Lower.
8. Release.
9. Retreat.

Why this matters:

Stage 4 proves that the whole task can work end to end when the object is in a known position. It is still not autonomous in the strongest sense, because the object pose is mostly assumed.

### Final Stage: Autonomous Pick-and-Place

The final script adds autonomy:

- The cube start position is randomized inside a validated region.
- The robot reads the cube's actual scene transform.
- The pick target is generated from the perceived cube position.
- Lula IK computes joint poses for the target positions.
- The robot checks grasp and placement success.
- The robot retries when the object is dropped, missed, or placed poorly.

This is the main transition from "scripted animation" to "robotic autonomy".

## What "Autonomous" Means Here

Autonomous does not mean the robot is intelligent in a human sense. In this project it means:

- The robot does not rely on one fixed cube coordinate.
- The robot observes the cube location from the current scene.
- The robot computes target poses from that observation.
- The robot plans joint commands from those target poses.
- The robot monitors task success.
- The robot can retry after some failures.

This is a standard meaning of autonomy in robotics: sense, plan, act, verify, recover.

The autonomy boundary is important. The system does not use a camera image, neural network, or object detector. Its perception source is the USD transform of the cube in simulation. That is valid for simulation development because the point is to validate the robot manipulation pipeline. In a real robot, the cube pose would come from a camera, motion-capture system, depth sensor, AprilTag, or another perception system.

## Key Beginner Concepts

### Robot

A robot is a machine that senses, computes, and acts. In this project, the YuMi robot acts through its arm joints and gripper joints.

### Manipulator

A manipulator is a robot arm. The YuMi arm is a manipulator because it moves an end effector through space.

### End Effector

The end effector is the tool at the end of the robot arm. Here, it is the right gripper.

### Gripper

A gripper is an end effector that holds objects. This project uses a two-finger gripper. The gripper must create contact forces on the cube.

### Joint

A joint is a moving connection between robot links. A robot arm pose is often defined by the angle or position of each joint.

### Link

A link is a rigid part of the robot between joints.

### Pose

A pose means position plus orientation. Position tells where something is. Orientation tells how it is rotated.

The cube pose includes its x, y, z position. The gripper TCP pose includes both position and orientation.

### Coordinate Frame

A coordinate frame is a reference system for measuring positions and rotations. In Isaac Sim, the world frame is the global coordinate system. A point such as `[0.340, -0.100, 0.0175]` means x, y, z in meters in that world frame.

### x, y, z Coordinates

In this project:

- x is one horizontal direction on the table.
- y is the other horizontal direction on the table.
- z is height.

The cube sits on the table, so its center z is half the cube size:

```text
CUBE_SIZE = 0.035 m
GROUND_CUBE_Z = CUBE_SIZE * 0.5 = 0.0175 m
```

### Rigid Body

A rigid body is an object that moves according to physics but does not deform. The cube is a rigid body. It can fall, slide, collide, and rotate.

### Collision Geometry

Collision geometry is the shape used by the physics engine to detect contact. It may be simpler than the visual mesh. The gripper fingers need usable collision geometry so the cube can be physically squeezed.

### Contact

Contact happens when two collision shapes touch. Contact is how the gripper applies force to the cube.

### Friction

Friction resists sliding between surfaces. High friction helps the gripper hold the cube. Without enough friction, the cube slips out even if the gripper closes.

### Restitution

Restitution controls bounciness. Restitution of zero means the cube should not bounce much after contact.

### Kinematic vs Dynamic Objects

A kinematic object is moved directly by commands and does not fully respond to forces. A dynamic object responds to physics.

The cube in the final script is dynamic:

```python
UsdPhysics.RigidBodyAPI.Apply(prim)
set_attr(prim, "physics:kinematicEnabled", False, Sdf.ValueTypeNames.Bool)
```

This matters because the cube is carried by contact physics, not artificially attached to the gripper.

### Drive

A drive is a simulated actuator. In this project, the script sets target positions for the robot joints and gripper joints. The physics engine moves the joints toward those targets using stiffness, damping, and max force.

### Stiffness

Stiffness describes how strongly a drive pulls toward its target. High stiffness makes the joint resist position error strongly.

### Damping

Damping resists velocity. It prevents oscillation and helps motion settle.

### Max Force

Max force limits how much force the drive can apply. If it is too low, the robot may not reach the target. If too high, the simulation can become harsh or unstable.

## The Final Script Architecture

The final script can be understood as several modules inside one file:

1. Project and runtime path setup.
2. Task constants.
3. Physics setup.
4. Scene object creation.
5. Lula IK descriptor generation.
6. IK solving.
7. Perception and metrics.
8. Task state machine.
9. Retry logic.
10. Result logging.

This single-file structure is intentional. For an Isaac Script Editor workflow, one self-contained script is easier to run and debug than a multi-package architecture.

## Project Root and Portability

The script does not depend on a hardcoded user path. It resolves the project root by looking for:

```text
yumi/yumi_description/urdf/yumi.urdf
```

This is important for GitHub portability. Another user can clone the repository into a different folder and the script can still locate the robot files.

The runtime generated Lula files are written to:

```text
.runtime/
```

This folder is ignored by Git because it is generated from tracked source files.

## Runtime Files and Why They Exist

The script generates:

```text
.runtime/yumi_lula_right_arm_descriptor.yaml
.runtime/yumi_lula_right_arm_tcp.urdf
```

These are not hand-authored source files. They are runtime artifacts for the IK solver.

### Lula Descriptor

The Lula descriptor tells the Lula kinematics solver which joints are active and how to interpret the robot model.

The descriptor includes:

- The right-arm joints used for planning.
- The root link.
- A default joint configuration.
- Fixed rules for unused joints.
- Simple collision sphere information.

Why it is needed:

The full YuMi model has two arms and grippers. The final task uses the right arm for manipulation. Lula needs a focused model of the planning chain. The descriptor tells Lula which part of the robot to solve.

### TCP URDF

The generated TCP URDF is based on the tracked YuMi URDF, but adds a fixed link:

```text
gripper_r_tcp
```

TCP means Tool Center Point. It is the point on the tool that the robot tries to place at a target. For a gripper, the TCP is usually near the grasp center or between the fingertips.

Why this matters:

If the solver targets the wrong link, the robot may place the gripper body at the object, not the grasp point. Adding a TCP gives the planner a meaningful target frame.

Physical meaning:

On a real robot, the TCP is calibrated. If the TCP is wrong by 5 mm, the gripper may miss the cube by 5 mm. In manipulation, small frame errors matter.

## The Cube and Workspace

The cube is defined as:

```text
CUBE_SIZE = 0.035 m
CUBE_MASS = 0.0005 kg
```

The cube is 35 mm wide. Its center height on the table is:

```text
0.0175 m
```

The placement target is:

```text
PLACE_XY = [0.340, -0.100]
```

The validated random pickup range is:

```text
RANDOM_PICKUP_X = [0.330, 0.334]
RANDOM_PICKUP_Y = [-0.190, -0.186]
```

This range is intentionally narrow. During testing, wider regions caused path contact, missed grasps, unstable approach trajectories, or placement margin issues.

This is realistic. Robots usually have a known operating envelope. A validated workspace is the region where the current gripper, object, planner, controller, and environment are known to work reliably.

## Why the Random Range Looks Small

The random range is about 4 mm by 4 mm. Since the cube is 35 mm wide, this visual movement may look almost identical in the viewport.

However, it is still randomized. The variation matters for testing because the planner must read the current cube position and compute the target from that position. It is a controlled autonomy test, not a large bin-picking problem.

In robotics, it is normal to start with small randomized variation. Once the system is stable, the workspace can be expanded carefully.

## Physics Setup

The function `setup_physics(stage)` prepares the physics scene and contact material.

It creates or verifies:

- A physics scene.
- A high-friction material.
- Ground collision.
- Finger collision settings.
- Contact offsets.
- Rest offsets.

The material uses:

```text
static friction = 80.0
dynamic friction = 60.0
restitution = 0.0
friction combine mode = max
restitution combine mode = min
```

### Why High Friction?

The cube is light and small. The gripper fingers need enough friction to carry it. In a real robot, friction depends on the finger material, object material, surface roughness, contact area, normal force, and contamination.

In simulation, contact between small objects can be numerically difficult. Higher friction can compensate for simplified collision geometry and imperfect contact modeling.

### Static vs Dynamic Friction

Static friction resists motion before sliding starts. Dynamic friction resists motion after sliding has started.

For grasping, static friction is especially important. A good grasp keeps the object from sliding in the first place.

### Contact Offset

Contact offset tells the physics engine to begin contact handling before shapes deeply penetrate. For small objects, contact offset can help prevent tunneling and unstable contact.

### Rest Offset

Rest offset controls the target separation distance at rest. A rest offset of zero means the surfaces are allowed to settle at actual contact.

### CCD

CCD means continuous collision detection. It helps prevent fast or small objects from passing through other objects between simulation frames.

The cube enables CCD:

```python
set_attr(prim, "physxRigidBody:enableCCD", True, Sdf.ValueTypeNames.Bool)
```

Physical implication:

In real life, objects cannot pass through fingers. In discrete simulation, they sometimes can if the time step misses the contact. CCD reduces that risk.

### Solver Iterations

The cube uses high solver iteration counts:

```text
solverPositionIterationCount = 96
solverVelocityIterationCount = 24
```

More iterations give the physics solver more chances to resolve contact constraints accurately. This is useful for grasping small objects.

Tradeoff:

More solver iterations can improve stability, but they cost computation time.

## Gripper Control

The gripper has two joints:

```text
/yumi/joints/gripper_r_joint
/yumi/joints/gripper_r_joint_m
```

The script commands the gripper using target positions:

```text
GRIPPER_OPEN = 0.035
GRIPPER_CLOSE = -0.008
GRIPPER_PLACE_RELEASE = 0.018
```

Open means the fingers are separated. Close means the fingers move inward. Release opens the fingers enough to let the cube settle at the target.

The gripper drive uses high stiffness, damping, and max force:

```text
stiffness = 18000.0
damping = 1800.0
maxForce = 9000.0
```

Why:

The gripper must close firmly enough to hold the cube against gravity and robot motion. If the drive is too weak, the cube slips. If it is too aggressive, contact can become unstable.

## Arm Control

The right arm has seven joints:

```text
yumi_joint_1_r
yumi_joint_2_r
yumi_joint_7_r
yumi_joint_3_r
yumi_joint_4_r
yumi_joint_5_r
yumi_joint_6_r
```

The script commands joint target positions in degrees. Each frame, it sets the drive targets for the current phase.

The arm drive uses:

```text
stiffness = 9000.0
damping = 900.0
maxForce = 10000.0
```

This is position control. The robot is not torque-controlled by a learned policy. It is commanded through target joint positions.

Physical implication:

On a real robot, this would correspond roughly to sending joint position targets to a controller. The real controller would enforce velocity, acceleration, torque, safety, and collision limits.

## Perception

Perception in this script means reading the cube's world transform from the USD scene:

```python
cube = world_translation(self.stage, CUBE_PATH)
```

If the cube exists, the script uses:

```python
perceived_xy = [float(cube[0]), float(cube[1])]
```

This is called scene-based perception.

### Why This Counts as Perception

The robot is not using a hardcoded cube coordinate. It reads the current object pose from the environment state. In simulation, the environment state is available directly.

### What It Does Not Do

It does not process camera pixels. It does not detect the cube from an image. It does not estimate pose from noisy sensor data.

### Real-World Equivalent

On a physical robot, this component would be replaced by:

- A calibrated RGB camera.
- A depth camera.
- AprilTag tracking.
- Motion capture.
- A pose estimation network.
- A structured-light scanner.

The rest of the pipeline can remain conceptually similar: get object pose, plan to object pose, act, verify.

## Motion Planning

Motion planning means computing robot commands that move the robot from its current configuration to desired task poses.

In this script, planning is not a full collision-aware sampling planner. It is a task-specific IK planner that generates joint configurations for important target points:

- Approach above the cube.
- Pick at the cube.
- Lift above the cube.
- Move above the place target.
- Lower to the place target.

The script then interpolates between these joint poses.

This is standard for a controlled tabletop pick-and-place task.

## Forward Kinematics

Forward kinematics answers this question:

If the joint angles are known, where is the robot hand?

Input:

```text
joint angles
```

Output:

```text
end-effector pose
```

The script uses Lula's forward kinematics inside the custom DLS solver:

```python
pos, _rot = solver.compute_forward_kinematics(IK_FRAME, q)
```

## Inverse Kinematics

Inverse kinematics answers the opposite question:

If the desired hand position is known, what joint angles should the robot use?

Input:

```text
target TCP position
```

Output:

```text
joint angles
```

IK is harder than FK because many joint combinations may reach the same point, and some targets may be unreachable.

The YuMi right arm has 7 joints, so it is redundant for a 3D position target. Redundancy means there can be many possible joint solutions.

## TCP: Tool Center Point

The TCP is the point the planner controls on the tool.

For grasping, the TCP should be near the physical center between the gripper fingers. If the TCP is wrong, the gripper may approach the cube incorrectly.

The script adds:

```text
gripper_r_tcp
```

to the generated runtime URDF.

## Lula IK

Lula is the kinematics solver used by Isaac Sim for robot motion generation. The final script builds a Lula-compatible descriptor and URDF, then uses Lula for forward kinematics while solving target poses.

The planner mode is:

```text
lula_tcp_differential_ik
```

## Damped Least Squares IK

The function `solve_dls_tcp_pose()` implements a damped least squares IK loop.

Damped least squares is an IK method that uses the Jacobian to reduce TCP position error while avoiding unstable jumps near singularities.

### Position Error

The solver computes:

```text
error = target_position - current_tcp_position
```

If the TCP is too far from the target, the solver updates the joint angles.

### Jacobian

The Jacobian describes how small changes in joint angles change the TCP position.

In simple terms:

```text
Jacobian = how each joint affects the hand position
```

The script estimates the Jacobian numerically by slightly increasing and decreasing each joint angle and measuring the TCP movement.

### Damping

Damping prevents the solver from making unstable large updates. It is controlled by:

```text
DLS_DAMPING = 0.035
```

### Step Limit

The solver limits each update:

```text
DLS_STEP_LIMIT_RAD = 0.045
```

This prevents the solver from jumping too far in one iteration.

### Joint Limits

The solver clamps joint angles to:

```text
JOINT_LIMITS_DEG
```

Why:

Real robot joints have mechanical limits. A simulated robot should not plan through impossible joint angles.

### Seed Pose

A seed pose is the starting guess for IK.

The script uses known stable poses as seeds:

- `PICK`
- `LIFT`
- `PLACE_ABOVE`
- `LOWER_PLACE`

Why:

IK solutions depend heavily on the starting guess. A good seed keeps the robot near a stable, previously validated posture.

## Why There Is a Fallback Planner

If Lula TCP IK fails, the script falls back to:

```text
legacy_bounded_workspace_pose_planner_fallback
```

This fallback uses a learned bounded joint-space relationship from earlier validated poses.

Why this is useful:

Robotics systems should fail gracefully. If the preferred planner cannot solve a target, a conservative backup can sometimes complete the task.

## Task Phases

The robot behavior is a state machine. A state machine divides the task into named phases and runs different logic in each phase.

The phases are:

```text
approach_above_cube
descend_to_cube
settle_open
close_gripper
lift
transport
lower_to_place
place_hold
release_open
retreat
final_settle
```

### approach_above_cube

The robot moves from ready pose to a pose above the cube. The gripper stays open.

Why:

Approaching from above reduces side contact with the cube.

### descend_to_cube

The robot moves down to the grasp pose.

Why:

The gripper must align with the cube before closing. Descending separately gives more controlled contact.

### settle_open

The gripper stays open at the pick pose for a short time.

Why:

Physics needs time to settle. Without this, closing can happen while the arm is still moving or vibrating.

### close_gripper

The gripper closes around the cube.

Why:

This creates contact and normal force.

### lift

The robot lifts the cube upward.

Why:

The first proof of a grasp is whether the cube rises with the gripper.

### transport

The robot carries the cube toward the place target.

Why:

This tests whether the grasp is stable during motion.

### lower_to_place

The robot lowers the cube near the target surface.

Why:

Dropping from too high can bounce or move the cube.

### place_hold

The robot pauses briefly at the place pose.

Why:

The cube and contact forces settle before release.

### release_open

The gripper opens partially.

Why:

The cube should separate from the fingers and remain near the target.

### retreat

The gripper moves away from the cube.

Why:

The robot must not still be touching or dragging the cube after release.

### final_settle

The robot waits while the cube settles.

Why:

Final verification should happen after motion and contact transients reduce.

## Smooth Interpolation

The script uses `smoothstep()` and `lerp_pose()` to interpolate between joint poses.

Linear interpolation alone can start and stop abruptly. Smoothstep makes the beginning and end of each motion softer.

Why this matters physically:

Abrupt commands can create high acceleration. High acceleration can shake the cube loose, create contact spikes, or destabilize the simulated drives.

## Grasp Metrics

The script computes several physical metrics:

```text
cube_to_pad_m
finger_imbalance_m
finger_distances_m
place_xy_error_m
```

### cube_to_pad_m

This is the distance from the cube center to a reference point between the gripper pads.

If this distance is too large, the cube is probably not centered in the gripper.

### finger_imbalance_m

This compares the cube distance to each fingertip.

If one finger is much closer than the other, the cube may be on one side instead of centered.

### place_xy_error_m

This is the horizontal distance between the final cube center and the desired place target.

The script accepts placement only if:

```text
final_place_xy_error_m < 0.015
```

That is 15 mm.

## Retry Logic

The script does not assume success. It checks conditions during the task.

It retries when:

- The cube is missing.
- The gripper did not center the cube after closing.
- The cube did not lift.
- The gripper lost centered contact during lift.
- The cube dropped during transport.
- The cube dropped far from the target.
- Final placement is outside tolerance.
- The gripper did not clear the cube after release.

The retry system is important because physics-based manipulation is uncertain. Contact can fail even when the planned trajectory is reasonable.

## Post-Close Lift Replanning

After the gripper closes, the cube may have shifted slightly. The script reads the cube's actual post-close position and replans the lift target.

Why this matters:

When fingers close, they can push the object. If the robot lifts based on the original cube pose, the lift may be slightly off. Reading the new cube pose makes the lift more robust.

Real-world meaning:

This is similar to using tactile sensing or visual servoing after grasp closure to update the object's estimated pose.

## Result Logging

The final result contains:

```text
passed
failure_reason
run_id
frames
attempts_used
max_attempts
initial_cube_xy
randomize_initial_cube_xy
place_xy
place_xy_tolerance_m
workspace_x
workspace_y
pickup_workspace_x
pickup_workspace_y
validated_pickup_area
perception
planner
planner_details
closed_loop_recovery
carry_assist
physical_grasp_required
final_cube_center
final_cube_to_pad_m
final_place_xy_error_m
attempts
samples
```

This is good robotics practice. A robot experiment should not only say "worked" or "failed". It should record enough data to explain what happened.

## Pass and Fail Criteria

A successful run requires:

- Cube exists.
- Cube was physically lifted.
- Cube was transported.
- Cube was released.
- Final cube height indicates it is on the table.
- Final XY error is within tolerance.
- Gripper is clear after release.

Current final tolerance:

```text
PLACE_XY_TOLERANCE = 0.015 m
```

That means the cube center must be within 15 mm of the target XY position.

## Experimental Observation

The 50-trial experiment previously showed:

```text
45 passed
5 timed out
```

The full recorded file contained:

```text
48 passed out of 55
7 timed out
```

No non-timeout failure reasons were logged in that result file.

Interpretation:

The system was generally able to complete the task when it finished. The remaining issue was execution time or repeated retries causing timeout, not a logged structural failure such as collision setup failure, missing cube, or explicit final placement failure.

## Physical Reality: What Transfers and What Does Not

### Concepts That Transfer Well

The following concepts are directly relevant to real robots:

- Coordinate frames.
- TCP calibration.
- Object pose estimation.
- Workspace limits.
- Joint limits.
- IK planning.
- Approach, grasp, lift, transport, place sequencing.
- Contact and friction.
- Verification after action.
- Retry and recovery.
- Result logging.

### Simulation Details That May Not Transfer Directly

Some values are simulation-specific:

- Very high friction coefficients.
- Exact gripper target values.
- Solver iteration counts.
- Contact offsets.
- Cube mass if it does not match the real object.
- Drive stiffness and damping.
- Perfect USD-based perception.

### What a Real Robot Would Need

To move from simulation to hardware, you would need:

- Real robot communication.
- Joint command interface.
- Hardware safety limits.
- Emergency stop behavior.
- Camera or sensor calibration.
- Object pose estimation.
- TCP calibration.
- Real gripper force control.
- Real friction/material testing.
- Collision checking against the real environment.
- Speed and acceleration limits.
- Human safety review.
- Many hardware trials.

## Why This Is a Standard Simulation Approach

This project follows a standard robotics simulation pattern:

1. Build a physically valid scene.
2. Validate collision and contact.
3. Validate simple motion.
4. Validate full task sequence.
5. Add perception.
6. Add planning.
7. Add physical interaction.
8. Add verification.
9. Add retry/recovery.
10. Log results.

This is the right order. Trying to build full autonomy before proving contact, gripper behavior, and motion feasibility usually leads to confusing failures.

## Important Limitations

### The Perception Is Not Camera-Based

The script reads cube transform directly from the simulator. This is acceptable for simulation autonomy but should be documented clearly.

### The Random Region Is Narrow

The random pickup region is only about 4 mm by 4 mm. The robot is not solving a broad arbitrary picking problem.

### The Planner Is Task-Specific

The planner is built around this table, this cube, this gripper, and these target regions. It is not a universal planner for any object anywhere.

### Collision-Aware Path Planning Is Limited

The final path is based on IK targets and joint interpolation. It is not a full global collision-aware planner that searches around obstacles.

### Contact Parameters Are Tuned

The friction and drive parameters are tuned for simulation success. That is normal, but it should be documented as tuned simulation behavior.

## How to Extend the System

### Increase the Random Pickup Region

Change:

```text
RANDOM_PICKUP_X
RANDOM_PICKUP_Y
```

Then run many trials. Increase slowly. If failures appear, inspect whether they are:

- Approach collisions.
- Missed grasps.
- Object pushing during descent.
- Lift failures.
- Transport drops.
- Placement misses.

### Change the Place Target

Change:

```text
PLACE_XY
```

Then verify that IK can reach:

- Place above.
- Lower place.
- Retreat.

### Use a Camera-Based Perception System

Replace `world_translation(stage, CUBE_PATH)` with a perception module that estimates cube pose from sensor data.

The rest of the script can still consume:

```text
perceived_xy
```

### Add Collision-Aware Planning

For more complex scenes, replace the current target-based IK and interpolation with a motion planner that checks for obstacles along the full path.

### Add Better Grasp Selection

Currently, the grasp approach is fixed. A more advanced system would choose grasp orientation based on object pose, object shape, and reachable gripper configurations.

## Beginner Glossary

### Autonomy

The ability of the robot to use sensor or scene information to decide what to do, rather than blindly replaying one fixed motion.

### Bounding Box

A simple rectangular region used to limit where an object or motion is allowed.

### Collision

The physical interaction that prevents objects from passing through each other.

### Contact Patch

The region where two objects touch.

### Control Loop

A repeated process of reading state, computing commands, and applying commands.

### Degrees of Freedom

The number of independent ways something can move. A 7-joint arm has 7 joint degrees of freedom.

### End Effector

The tool attached to the end of the robot arm.

### Forward Kinematics

Computing hand pose from joint values.

### Inverse Kinematics

Computing joint values from a desired hand pose.

### Jacobian

A matrix that tells how changes in joint values affect motion of the end effector.

### Lula

Isaac Sim's robot motion generation and kinematics system used here for kinematics solving.

### Pose

Position plus orientation.

### Prim

A USD scene object. In Isaac Sim, robots, cubes, joints, and meshes are represented as prims.

### Rigid Body

An object simulated by physics that can move and collide without deforming.

### State Machine

A program structure where the robot moves through named phases like approach, grasp, lift, transport, and release.

### TCP

Tool Center Point. The point on the end effector that the robot tries to place at the target.

### USD

Universal Scene Description. The scene format used by Isaac Sim to represent objects, transforms, materials, and robot structure.

### Workspace

The region where the robot is allowed or able to operate.

## Practical Debugging Guide

### If the cube is not visible

Check that the script created:

```text
/World/Hold_Test_Cube_35mm
```

Also check whether the timeline is stopped or playing. The script resets the scene for the next play cycle when playback stops.

### If the robot does not move

Check that:

- The stage contains `/yumi`.
- The script was run successfully.
- The ready JSON was created.
- The Isaac timeline is playing.

### If IK fails

Check:

- The target is inside the reachable workspace.
- The generated `.runtime/` files exist.
- The TCP frame is correct.
- The seed pose is close to a valid solution.

### If the cube slips

Check:

- Friction material.
- Gripper close target.
- Gripper drive force.
- Finger collision geometry.
- Lift speed.
- Transport acceleration.

### If the cube is pushed before grasp

Check:

- Approach height.
- Descent path.
- Cube random range.
- TCP XY correction.
- Gripper orientation.

### If the cube places outside tolerance

Check:

- `TCP_PLACE_XY_CORRECTION`.
- Release timing.
- Lowering height.
- Gripper clearance.
- Whether the cube sticks to a finger during retreat.

## UI-Based Debugging Lab

This section gives hands-on UI procedures for diagnosing the most common issues. It is written like a lab exercise so a beginner can follow it step by step.

### Lab 1: Confirm the Robot Exists

Goal:

Verify that the stage contains the YuMi robot in the location expected by the script.

Steps:

1. Open the Stage panel.
2. Look for:

```text
/yumi
```

3. If `/yumi` is not visible, expand scene roots until you find the robot.
4. If the robot exists under a different name, the final script will not find it.

Expected result:

```text
/yumi
```

exists.

Why:

The script checks:

```python
self.stage.GetPrimAtPath("/yumi")
```

If this fails, the robot controller cannot run.

### Lab 2: Confirm the Cube Is Dynamic

Goal:

Verify that the cube is a physics object, not just a visual object.

Steps:

1. Run the final autonomous script.
2. Before pressing Play, open the Stage panel.
3. Click:

```text
/World/Hold_Test_Cube_35mm
```

4. Open the Properties panel.
5. Confirm that physics APIs or sections exist for:

```text
Collision
Rigid Body
Mass
```

Expected result:

The cube has collision, rigid body, and mass properties.

Why:

A visual-only cube cannot be grasped. The gripper can only physically interact with objects that participate in collision and rigid body simulation.

### Lab 3: Confirm the Cube Is On the Table

Goal:

Check the cube z position.

Steps:

1. Click the cube in the Stage panel.
2. Read its Translate Z value.

Expected value:

```text
about 0.0175
```

Why:

The cube is 0.035 m tall. If it is resting on the ground, its center should be half that height above the ground.

If z is too low:

The cube may intersect the table.

If z is too high:

The cube may fall before the robot grasps it.

### Lab 4: Confirm the Target Marker

Goal:

Verify where the robot is trying to place the cube.

Steps:

1. In the Stage panel, click:

```text
/World/Final_Place_Target
```

2. Look for the marker in the viewport.
3. Switch to top view if needed.

Expected location:

```text
x = 0.340
y = -0.100
```

Why:

The target marker lets you visually compare final cube placement with the desired placement location.

### Lab 5: Confirm the Perceived Cube Marker

Goal:

Verify that the robot's perceived cube location matches the actual cube.

Steps:

1. Click:

```text
/World/Final_Perceived_Cube_Target
```

2. Compare it with:

```text
/World/Hold_Test_Cube_35mm
```

Expected result:

The perceived marker should be centered around the cube's XY position.

Why:

If perceived position and actual position differ, the robot will plan toward the wrong location.

### Lab 6: Watch the Gripper During Close

Goal:

Determine whether the grasp is centered.

Steps:

1. Run the script.
2. Press Play.
3. Zoom the viewport near the cube.
4. Watch the gripper during the close phase.

Good behavior:

- The cube is between both fingers.
- Fingers close symmetrically around it.
- The cube does not shoot out or get pushed away.

Bad behavior:

- One finger hits the cube first and pushes it.
- The cube is outside the gripper opening.
- The cube rotates sharply.
- The cube slides before closing finishes.

Why:

Most manipulation failures begin at grasp closure. If the grasp is not centered, later lift and transport phases are unlikely to succeed.

### Lab 7: Watch the First Lift

Goal:

Verify whether the cube is actually grasped.

Steps:

1. Continue watching after close.
2. During lift, check whether the cube rises with the gripper.

Good behavior:

The cube rises and remains between the fingers.

Bad behavior:

The gripper rises while the cube stays on the table.

Why:

Lift is the first physical proof that the grasp worked.

### Lab 8: Watch Transport

Goal:

Check whether the cube remains stable during movement.

Steps:

1. Watch the cube while the robot moves toward the target.
2. Look for sliding, spinning, or dropping.

Good behavior:

The cube remains close to the gripper pad reference.

Bad behavior:

The cube slips downward, separates from the fingers, or falls.

Why:

Transport introduces acceleration. A grasp that survives static lift may still fail during motion.

### Lab 9: Watch Release

Goal:

Check whether the cube separates cleanly from the gripper.

Steps:

1. Watch the lower-to-place and release phases.
2. Observe whether the cube stays near the target marker.
3. Observe whether the gripper drags the cube during retreat.

Good behavior:

- Cube settles near the marker.
- Fingers open without pulling the cube.
- Gripper retreats clear of the cube.

Bad behavior:

- Cube sticks to one finger.
- Cube is dragged during retreat.
- Cube tips, bounces, or slides away.

Why:

A pick-and-place task is not complete when the cube arrives above the target. It is complete only when the cube is released and remains in place.

### Lab 10: Compare UI Observation With JSON Output

Goal:

Learn how visual behavior maps to logged data.

Steps:

1. Run a complete task.
2. Open:

```text
final_autonomous_pick_place_result.json
```

3. Compare UI observations with:

```text
passed
failure_reason
final_cube_center
final_place_xy_error_m
attempts_used
samples
```

Expected learning:

The JSON file is the numerical record of what you saw in the UI.

## UI Panels and Their Robotics Meaning

### Stage Panel

The Stage panel is the scene hierarchy. It shows all USD prims.

Robotics meaning:

It is the world model. If an object is not in the Stage panel, the robot script usually cannot interact with it.

### Viewport

The viewport is the visual 3D scene.

Robotics meaning:

It lets you observe motion, contact, collision, slipping, and placement.

### Properties Panel

The Properties panel shows attributes of the selected prim.

Robotics meaning:

It lets you inspect transforms, mass, collision, drives, materials, and other physical settings.

### Timeline

The timeline controls simulation playback.

Robotics meaning:

It starts and stops physics time. Without timeline playback, the robot controller may be prepared but not actively executing.

### Console or Log Panel

The log panel shows script messages.

Robotics meaning:

It explains the controller's internal status, warnings, planner failures, and final results.

## UI Workflow for Documentation Screenshots

If you need screenshots for a report, capture these views:

1. Full scene with YuMi, cube, and target marker before Play.
2. Close-up of gripper approaching cube.
3. Gripper closed around cube.
4. Cube lifted from table.
5. Cube transported above target.
6. Cube released at target.
7. Final cube position near marker.
8. Properties panel showing cube transform.
9. Stage panel showing key prims.
10. Result JSON showing pass/fail and final placement error.

Why these screenshots are useful:

They tell the story of the autonomous pipeline visually. A reader can see perception target, grasp, lift, transport, placement, and verification.

## Documentation Statement for Reports

The final autonomous YuMi robot was developed through a staged simulation workflow. Early stages validated the robot model, collision behavior, gripper contact, and scripted motion. The final stage introduced scene-based object perception, runtime TCP IK planning with Lula, randomized validated cube placement, physical gripper-based object transport, closed-loop task verification, and retry recovery. The system performs pick-and-place without kinematic carry assist, meaning the cube must be held by simulated contact and friction. The final script records result metrics including pass/fail status, placement error, attempts used, planner details, and sampled physical state.

## Deep Implementation Walkthrough

This section explains the final script in the order a beginner should understand it. The goal is not only to explain what each code block does, but why it exists in a robot system.

### 1. Imports

The script imports Python standard libraries:

```python
import builtins
import json
import math
import os
import random
import time
from pathlib import Path
```

Their roles are:

- `builtins`: stores persistent controller objects between repeated Script Editor runs.
- `json`: writes ready/result output files in a structured format.
- `math`: converts between degrees and radians and supports numerical calculations.
- `os`: reads environment-related behavior when needed.
- `random`: samples randomized cube start positions.
- `time`: creates run IDs.
- `Path`: builds portable file paths.

The Isaac and USD imports are:

```python
import carb
import omni.kit.app
import omni.physx
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
```

Their roles are:

- `carb`: Isaac logging.
- `omni.kit.app`: access to the update event stream.
- `omni.physx`: physics reset and PhysX integration.
- `omni.timeline`: play/stop timeline state.
- `omni.usd`: access to the current USD stage.
- `Gf`: vectors and matrices.
- `Sdf`: USD value types.
- `Usd`: time codes and scene primitives.
- `UsdGeom`: geometry and transforms.
- `UsdPhysics`: physics APIs such as rigid bodies, collisions, and mass.
- `UsdShade`: material binding, including physics material binding.

Why this matters:

An Isaac Sim robot script is not only a Python program. It is a program that edits and controls a USD scene, participates in Isaac's update loop, and uses PhysX for simulation. The imports reflect those responsibilities.

### 2. Project Root Resolution

The function:

```python
resolve_project_root()
```

finds the project folder by looking for:

```text
yumi/yumi_description/urdf/yumi.urdf
```

This is better than hardcoding:

```text
C:/Users/someone/Documents/...
```

Why:

Hardcoded paths break when the project is cloned to another computer. A portable robot project must find its files relative to the repository, not relative to one developer's machine.

Physical implication:

In a real robotics lab, multiple people may run the same simulation on different workstations. If the code depends on one person's username, the robot project is not reproducible.

### 3. Output Files

The script defines:

```python
OUT = PROJECT_ROOT / "final_autonomous_pick_place_result.json"
READY_OUT = PROJECT_ROOT / "final_autonomous_pick_place_ready.json"
```

`READY_OUT` is written when the script has prepared the scene and is ready for the user to press Play.

`OUT` is written when the run finishes.

Why use JSON:

JSON is structured and machine-readable. A result file can be parsed by scripts, summarized in reports, or compared across experiments.

### 4. Runtime Lula Files

The script defines:

```python
RUNTIME_DIR = PROJECT_ROOT / ".runtime"
LULA_DESCRIPTOR_PATH = RUNTIME_DIR / "yumi_lula_right_arm_descriptor.yaml"
LULA_TCP_URDF_PATH = RUNTIME_DIR / "yumi_lula_right_arm_tcp.urdf"
```

These files are generated. They are not source truth. The source truth is:

```text
yumi/yumi_description/urdf/yumi.urdf
```

and the constants in the Python script.

Why put them under `.runtime/`:

- They are easy to find.
- They are not hidden in a machine temp folder.
- They can be regenerated.
- They should not be committed to Git.

### 5. USD Prim Paths

The script uses USD paths:

```python
CUBE_PATH = "/World/Hold_Test_Cube_35mm"
PLACE_MARKER_PATH = "/World/Final_Place_Target"
PERCEPTION_MARKER_PATH = "/World/Final_Perceived_Cube_Target"
MAT_PATH = "/World/yumi_gripper_hold_physics_material"
GROUND_PATH = "/World/defaultGroundPlane"
```

A USD path identifies an object in the scene. It is similar to a file path, but it points to an object in the virtual world.

For example:

```text
/World/Hold_Test_Cube_35mm
```

means the cube object under the scene root `/World`.

Why paths matter:

If a robot script cannot reliably find the object, it cannot perceive, manipulate, or validate it.

### 6. Task Geometry

Important constants:

```python
CUBE_SIZE = 0.035
GROUND_CUBE_Z = CUBE_SIZE * 0.5
PLACE_XY = [0.340, -0.100]
```

The cube size is 35 mm. If the cube sits on the ground, the cube center must be half the cube height above the ground:

```text
z = 0.035 / 2 = 0.0175 m
```

Why center height matters:

Simulators usually position cubes by their center, not their bottom face. If a cube's center is placed at z = 0, half the cube is below the table. If placed too high, it falls before grasping.

### 7. Workspace Limits

The script defines:

```python
WORKSPACE_X = [0.325, 0.380]
WORKSPACE_Y = [-0.210, -0.095]
PICKUP_WORKSPACE_X = [0.325, 0.350]
PICKUP_WORKSPACE_Y = [-0.205, -0.185]
RANDOM_PICKUP_X = [0.330, 0.334]
RANDOM_PICKUP_Y = [-0.190, -0.186]
```

These are not arbitrary. They represent regions with different meanings:

- `WORKSPACE_X/Y`: broad planning guard.
- `PICKUP_WORKSPACE_X/Y`: allowed pickup region.
- `RANDOM_PICKUP_X/Y`: tested randomized spawn region.

Why have multiple regions:

A robot may physically reach a broad area but only grasp reliably in a smaller area. Reachability and reliability are different.

### 8. Excluded Regions

The script documents known problematic regions:

```text
x below about 0.330 can let the approach/descent path push the cube before grasp
x above about 0.336 was not reliable in random testing
y below about -0.190 can let the descend path sweep the cube before grasp
y above about -0.186 was too close to placement tolerance in earlier testing
x >= 0.345 and y <= -0.200 is not validated
```

This is important engineering documentation. It records not only what works, but what was tested and rejected.

Real robotics implication:

A real robot deployment often has a validated process window. The robot may be physically capable of many motions, but only a subset has been tested enough to trust.

### 9. Stable Pose Seeds

The script includes stable joint poses:

```python
PICK
LIFT
PLACE_ABOVE
LOWER_PLACE
RETREAT
RIGHT_READY
LEFT_HOLD_AWAY
```

These are not final commands only. They are also seed poses for IK.

Why seed poses are valuable:

Inverse kinematics is easier when the solver starts near a known good configuration. Without good seeds, the solver may find awkward poses, fail, or choose joint angles that are reachable mathematically but poor for physical grasping.

### 10. Gripper Values

The gripper constants:

```python
GRIPPER_OPEN = 0.035
GRIPPER_PLACE_RELEASE = 0.018
GRIPPER_CLOSE = -0.008
```

These are target positions for the gripper joints.

Why release is not simply full open at first:

During placement, opening too aggressively can disturb the cube. A partial release lets the object settle before the gripper retreats and opens more.

Physical implication:

A real gripper often releases gently. A sudden release can flick, drag, or tip an object.

### 11. Failure Thresholds

The script defines:

```python
PLACE_XY_TOLERANCE = 0.015
BAD_GRIP_PAD_DISTANCE_M = 0.045
BAD_GRIP_FINGER_IMBALANCE_M = 0.038
MIN_LIFTED_CUBE_Z = 0.050
NEAR_PLACE_NO_REGRASP_RADIUS_M = 0.055
```

These numbers convert physical observations into decisions.

For example:

- If cube height is below `MIN_LIFTED_CUBE_Z` during lift, the cube was not lifted.
- If final XY error is greater than `PLACE_XY_TOLERANCE`, the placement failed.
- If finger imbalance is too high, the grasp is probably not centered.

Why thresholds are necessary:

Robots operate in continuous space, but software must make discrete decisions. Thresholds define when "close enough" is accepted and when recovery is needed.

## Algorithm Summary in Pseudocode

The final autonomous behavior can be summarized like this:

```text
load current USD stage
verify /yumi exists
create or update physics material
randomly choose cube XY inside validated pickup region
create dynamic cube at chosen XY
create visual target markers
set robot arms to ready positions
open gripper
read cube world position
compute pick, lift, and place TCP targets
solve IK for each target
write ready file
wait for Isaac timeline Play

while timeline is playing and task is not done:
    choose current phase from attempt frame
    compute current arm pose and gripper command
    apply joint targets
    measure cube and gripper relationship
    if failure condition is detected:
        if attempts remain:
            open gripper
            read current cube position
            replan from perception
            restart attempt
        else:
            write failed result
            stop task
    if sequence reaches final settle:
        verify final cube position and gripper clearance
        write pass/fail result
```

This pseudocode is the full autonomy loop in plain language.

## The Sense-Plan-Act-Verify-Recover Loop

The final robot follows the classic robot autonomy loop:

```text
Sense -> Plan -> Act -> Verify -> Recover
```

### Sense

The script reads the cube pose from the scene.

```python
cube = world_translation(self.stage, CUBE_PATH)
```

### Plan

The script converts the cube pose into TCP targets and solves IK.

```python
pick_target = [pick_tcp_xy[0], pick_tcp_xy[1], TCP_PICK_Z]
approach_target = [pick_tcp_xy[0], pick_tcp_xy[1], TCP_LIFT_Z]
```

### Act

The script applies joint and gripper targets each frame.

```python
set_arm_pose(self.stage, RIGHT_ARM_JOINTS, pose)
set_gripper(self.stage, gripper)
```

### Verify

The script checks whether the cube was grasped, lifted, placed, and released.

```python
retry, reason = self.should_retry()
```

### Recover

If failure is detected, the script replans and retries.

```python
self.plan_from_perception(update_state=False)
```

This loop is the heart of robotics autonomy.

## Detailed Coordinate Frame Explanation

Robotics requires careful thinking about coordinate frames.

### World Frame

The world frame is the global coordinate system in the simulator. The cube and target positions are specified in this frame.

Example:

```text
PLACE_XY = [0.340, -0.100]
```

This means the target is 0.340 m along x and -0.100 m along y in the world.

### Robot Base Frame

The robot base frame is attached to the robot base. In many robot systems, planning happens relative to the robot base. In this script, the simulator stage and Lula model are aligned so the world/robot reference is consistent for the task.

### Link Frames

Each robot link has its own frame. A link frame moves when the robot joints move.

### TCP Frame

The TCP frame is the frame attached to the useful tool point. Here it is `gripper_r_tcp`.

Why this hierarchy matters:

If the cube is measured in world coordinates but the robot planner expects base coordinates, the target must be transformed. In this specific setup, the script uses a consistent scene/model alignment, so the target positions are directly usable by the kinematics solver.

Real-world caution:

In real hardware, frame calibration is one of the most common sources of failure. If the camera frame, robot base frame, and TCP frame are misaligned, the robot will miss the object even if the code is logically correct.

## Beginner Mathematics of IK

A beginner does not need advanced robotics math to understand the idea.

Suppose the robot hand is at:

```text
current = [0.320, -0.180, 0.120]
```

and the target is:

```text
target = [0.332, -0.188, 0.0175]
```

The position error is:

```text
error = target - current
```

This tells the solver which direction the hand needs to move.

The hard part is that the robot cannot directly command "hand move by this vector". It commands joint angles. The Jacobian tells how joint angle changes affect hand movement.

In simplified form:

```text
hand_motion = Jacobian * joint_motion
```

IK tries to invert this relationship:

```text
joint_motion = something_like_inverse(Jacobian) * hand_error
```

But the Jacobian may not be perfectly invertible. Damped least squares adds damping to make the calculation more stable.

This is why the method is called "damped least squares":

- "least squares" means it finds a joint update that reduces error as much as possible.
- "damped" means it avoids unstable, overly large movements.

## Singularity Explanation

A singularity is a robot configuration where one or more motion directions become difficult or impossible. Near a singularity, small Cartesian hand motions can require very large joint motions.

Why damping helps:

Without damping, the IK solver may command huge joint changes near singularities. With damping, it chooses a smaller, safer update even if that means not reaching the target perfectly in one step.

Physical meaning:

Real robots also behave poorly near singularities. They may move joints very fast to achieve small tool motions. Industrial robot controllers usually include singularity handling.

## Why the Script Uses Position-Only IK

The DLS solver in this script focuses primarily on TCP position. It uses validated gripper orientation matrices and seed poses to keep the robot near acceptable orientations.

Why not solve full 6D pose every time:

Full pose IK includes both position and orientation. It is more constrained and can fail more easily. For this task, the critical requirement is that the gripper center reaches the cube and place positions while staying near known stable orientations.

This is a pragmatic engineering decision:

- Use validated seed poses for orientation behavior.
- Use position IK to adapt to small cube XY changes.
- Keep the random workspace narrow enough that the orientation remains acceptable.

## Why the Left Arm Is Moved Away

The script sets:

```python
LEFT_HOLD_AWAY = [45, -25, -25, 35, 20, 25, -15]
```

The left arm is not used for the task. Moving it away prevents accidental collisions or visual clutter.

Real-world implication:

Unused robot arms, tools, fixtures, or cables must be placed in safe configurations before an automated task begins.

## Why There Are Visual Markers

The script creates:

```text
/World/Final_Place_Target
/World/Final_Perceived_Cube_Target
```

These are square markers in the scene.

Why:

Markers help humans debug autonomy. If the robot fails, the user can visually compare:

- where the cube actually is,
- where the robot thinks the cube is,
- where the place target is.

This is a common robotics debugging practice. Good robot systems expose their internal beliefs to the operator.

## Frame-by-Frame Timeline Control

The script subscribes to the Isaac update event stream:

```python
stream.create_subscription_to_pop(self.on_update, name="yumi_final_autonomous_pick_place")
```

This means `on_update()` runs repeatedly while Isaac updates.

Why not run everything in one blocking loop:

Isaac Sim is interactive. The physics engine, UI, and timeline need to keep updating. A blocking loop can freeze the simulator. An update callback lets the robot controller apply commands one frame at a time while physics continues.

Real-world equivalent:

Real robots also run control loops repeatedly. A robot controller might update at 100 Hz, 250 Hz, 500 Hz, or faster. Each cycle reads state and sends commands.

## Why the Script Resets on Stop

In `on_update()`, when the timeline stops after playing, the script prepares the scene for the next run.

Why:

This makes repeated manual testing easy. The user can press Stop, then Play again, and the cube and robot reset to a new prepared state.

This is why the cube may be randomized again after stopping.

## Detailed Phase Timing

The script uses frame counts:

```text
APPROACH_FRAMES = 70
DESCEND_FRAMES = 65
SETTLE_OPEN_FRAMES = 25
CLOSE_FRAMES = 140
LIFT_FRAMES = 110
TRANSPORT_FRAMES = 130
LOWER_FRAMES = 95
PLACE_HOLD_FRAMES = 20
RELEASE_FRAMES = 100
RETREAT_FRAMES = 90
FINAL_SETTLE_FRAMES = 60
```

These are not seconds directly. They are frames. The real time depends on the simulator update rate.

Why frame counts matter:

Each phase must be long enough for the arm and object physics to respond. Too few frames can create aggressive motion. Too many frames can make the experiment slow.

Physical implication:

Robot motion timing affects grasp stability. A grasp that works at slow speed can fail at high speed because acceleration creates inertial forces on the object.

## Force, Acceleration, and Why Objects Drop

When the gripper carries a cube, the cube experiences gravity and acceleration.

Gravity pulls downward.

When the robot accelerates horizontally or vertically, the cube also experiences inertial effects. The gripper must provide enough friction to resist sliding.

Simplified idea:

```text
friction force must be greater than forces trying to make the cube slip
```

If the robot moves too fast:

- the cube can slide,
- the cube can rotate,
- contact can break,
- the gripper can lose centered hold.

This is why the script uses smooth interpolation and phase timings instead of abrupt jumps.

## Why Contact Grasping Is Hard in Simulation

Contact is difficult because the simulator solves many constraints at discrete time steps.

For a grasp, the simulator must handle:

- finger-cube contact,
- cube-ground contact,
- friction at contact points,
- gripper drive force,
- gravity,
- arm motion,
- collision geometry,
- object mass,
- numerical tolerances.

Small objects make the problem harder. A 35 mm cube gives little room for error. A few millimeters of collision or frame error can determine whether the grasp succeeds.

This is why the script includes careful friction, solver iterations, contact offset, and retry logic.

## Why No Kinematic Carry Assist Is Important

Some simulations cheat by attaching the object to the gripper after grasp. That is called kinematic carry assist or scripted attachment.

This final script does not do that.

The result field explicitly records:

```text
carry_assist = False
physical_grasp_required = True
```

Why this matters:

Without carry assist, the cube must stay in the gripper because contact physics works. This is closer to real manipulation than simply parenting the cube to the robot hand.

Tradeoff:

Physical grasping is harder and less deterministic. It can fail because of contact, friction, or timing. But it is more meaningful as a robotics simulation.

## Understanding Every Failure Reason

The script can generate several failure or retry reasons.

### missing_cube

The cube prim was not found in the USD stage.

Meaning:

The object does not exist or was removed unexpectedly.

### initial_cube_outside_validated_pickup_workspace

The chosen cube start location is outside the validated pickup workspace.

Meaning:

The script refuses to run a position that is not in the tested safe region.

### no_centered_grip_after_close

The cube is too far from the gripper pad reference after closing.

Meaning:

The gripper probably closed without properly capturing the cube.

### side_contact_not_centered_grip

The cube is much closer to one finger than the other.

Meaning:

The cube may be pinched on one side or contacted asymmetrically.

### cube_not_lifted

During the lift phase, the cube's z height is too low.

Meaning:

The cube stayed on the table or slipped immediately.

### lost_centered_grip_during_lift

The cube was initially grasped but moved away from the gripper pad during lifting.

Meaning:

The grasp failed during motion.

### cube_dropped_before_place

The cube fell before reaching the target.

Meaning:

Transport or lowering failed.

### near_target_but_outside_precision_tolerance

The cube landed near the target but outside the strict placement tolerance.

Meaning:

The task almost succeeded but did not meet the defined accuracy requirement.

### final_place_verification_failed

Final placement was not acceptable.

Meaning:

Either the cube was too high, missing, or outside tolerance.

### gripper_not_clear_after_release

The cube is still too close to the gripper after release.

Meaning:

The gripper may still be touching, trapping, or dragging the cube.

## Why Retry Is Better Than Blind Replay

Blind replay means the robot executes a fixed sequence and never checks the object. If the cube slips, the robot continues as if nothing happened.

The final script does better:

- It checks during close.
- It checks during lift.
- It checks during transport.
- It checks during final settle.
- It replans from the current cube position.

This is a major step toward real robotics. Real robots must respond to failure because physical interaction is uncertain.

## Verification Philosophy

A good robotic task should define success in measurable terms.

Bad success definition:

```text
The robot looked like it placed the cube.
```

Better success definition:

```text
The cube center ended within 15 mm of the target, the cube was on the table, and the gripper cleared the cube.
```

The final script uses the better approach.

## How the Manual's Concepts Map to Code

| Concept | Code Location or Symbol | Meaning |
|---|---|---|
| Cube object | `CUBE_PATH` | USD path of the cube |
| Target location | `PLACE_XY` | Desired final XY position |
| Random start | `choose_initial_cube_xy()` | Samples cube start |
| Physics setup | `setup_physics()` | Contact/friction preparation |
| Cube creation | `create_cube()` | Creates dynamic cube |
| Perception | `world_translation()` | Reads object pose |
| TCP | `IK_FRAME` | Tool center frame |
| Runtime IK files | `ensure_lula_descriptor()` | Generates Lula descriptor and TCP URDF |
| IK solve | `solve_dls_tcp_pose()` | Computes joint poses |
| Planning | `plan_from_perception()` | Converts cube pose into robot poses |
| State machine | `attempt_pose()` | Defines phase motion |
| Verification | `should_retry()` | Detects failure |
| Recovery | `plan_from_perception()` after retry | Replans from current cube |
| Logging | `finish()` | Writes final result |

## Reproducibility Checklist

Before pushing or sharing the project, verify:

- No hardcoded personal paths are in source files.
- `.runtime/` is ignored by Git.
- Generated JSON result files are not required to run.
- The final script can find `yumi.urdf`.
- The stage contains `/yumi`.
- The cube is created by the script, not manually required.
- The result file is generated after a run.
- Documentation identifies limitations honestly.
- The random pickup region is documented.
- The physical grasp requirement is documented.

## Suggested GitHub README Summary

For the main repository README, a shorter description could be:

```text
This project implements a staged Isaac Sim YuMi pick-and-place workflow.
The final autonomous script reads the cube pose from the live USD scene,
plans TCP targets using Lula-based IK, physically grasps the cube using
gripper contact and friction, transports it to a target location, verifies
placement accuracy, and retries on detected manipulation failures.
```

## Suggested Report Abstract

This project develops an autonomous pick-and-place behavior for an ABB YuMi robot in Isaac Sim. The work follows a staged robotics simulation process: validating the robot model and collisions, tuning gripper-object contact, confirming joint-space motion, executing a scripted pick-and-place sequence, and finally adding scene-based perception, IK planning, randomized object initialization, physical grasping, and closed-loop recovery. The final system reads the cube pose from the USD scene, generates TCP targets, solves right-arm joint configurations using a Lula-based damped least squares IK method, executes a phased grasp and place state machine, and validates success using cube position, gripper clearance, and placement error. The cube is carried through simulated physical contact rather than kinematic attachment, making the manipulation result dependent on collision, friction, mass, drive settings, and timing.

## Suggested Methodology Section

The methodology used in this project is incremental simulation validation. The robot was not programmed directly for final autonomy. Instead, the system was built from simpler physical and control capabilities. First, the robot model and collision geometry were prepared. Next, the gripper was tested for stable contact with a small cube. Then joint-space movement was validated while holding the cube. After that, a full pick-and-place sequence was implemented using known poses. Finally, the fixed-position assumption was relaxed by adding randomized cube placement, scene-based pose perception, TCP target generation, inverse kinematics planning, physical grasp verification, and retry recovery. This staged process isolates failure sources and makes the final autonomous behavior easier to debug, explain, and reproduce.

## Suggested Results Section

The final autonomous system was evaluated using repeated randomized trials within a validated pickup region. In the 50-trial experiment, 45 trials passed and 5 trials timed out. The full recorded result file contained 55 trials, of which 48 passed and 7 timed out. The failed entries were timeout failures rather than logged manipulation failures such as missing cube, explicit final placement failure, or loss of object contact. These observations suggest that within the tested narrow pickup region, the system is generally capable of completing the physical pick-and-place behavior, while runtime and retry duration remain practical limitations.

## Suggested Limitations Section

The final system should be interpreted as a simulation autonomy implementation rather than a complete hardware deployment. The perception system reads cube pose directly from the simulator's USD state instead of estimating pose from camera data. The randomized pickup region is intentionally narrow because wider regions produced approach, descent, and placement reliability issues during testing. The planner is task-specific and does not perform general global collision-aware planning. Contact parameters, drive gains, friction values, and solver iteration counts are tuned for this simulated cube and gripper setup. Deployment on a physical YuMi would require real sensor calibration, TCP calibration, real gripper force validation, collision safety review, speed limits, controller integration, and hardware experiments.

## Suggested Conclusion

The final autonomous YuMi pick-and-place implementation demonstrates a complete simulated manipulation pipeline: perception, planning, action, verification, and recovery. The robot uses the live scene state to locate the cube, adapts its pick pose using TCP IK, performs a physical contact-based grasp, transports the object to a target, and verifies placement accuracy. The staged development process produced a system that is easier to understand and debug because each earlier stage validated one necessary part of the final behavior. Within the scope of Isaac Sim tabletop manipulation, the final implementation is a standard and defensible autonomous robotics simulation workflow.

## Beginner Exercises

These exercises help a new learner understand the system by changing one idea at a time.

### Exercise 1: Observe Randomization

Run the final script several times and record `initial_cube_xy` from the ready/result JSON.

Expected learning:

The cube is randomized, but only within a few millimeters.

### Exercise 2: Change Placement Tolerance

Change:

```text
PLACE_XY_TOLERANCE
```

Try values:

```text
0.020
0.015
0.010
```

Expected learning:

Stricter tolerances reduce pass rate because the robot must place more accurately.

### Exercise 3: Reduce Friction

Lower static and dynamic friction in `setup_physics()`.

Expected learning:

The cube slips more easily. Grasping depends on material properties.

### Exercise 4: Increase Random Range

Slightly expand:

```text
RANDOM_PICKUP_X
RANDOM_PICKUP_Y
```

Expected learning:

The robot may start failing because the validated workspace was narrow for physical reasons.

### Exercise 5: Disable Retry

Set:

```text
MAX_ATTEMPTS = 1
```

Expected learning:

Recovery significantly affects success. A robot that never retries is less robust.

### Exercise 6: Change Motion Timing

Reduce `TRANSPORT_FRAMES` or `LIFT_FRAMES`.

Expected learning:

Faster motion can destabilize grasping due to acceleration and contact dynamics.

## A Beginner's Mental Model of the Whole System

Think of the final robot like a careful human hand:

1. It looks where the cube is.
2. It moves above the cube.
3. It lowers gently.
4. It closes its fingers.
5. It checks that the cube is actually held.
6. It lifts.
7. It carries the cube.
8. It lowers near the target.
9. It opens the fingers.
10. It moves away.
11. It checks where the cube ended.
12. If something went wrong, it tries again.

This is robotics in simple terms. The code implements each of those steps using coordinate frames, kinematics, physics, and verification thresholds.

## Why This Project Is Educationally Valuable

This project teaches more than how to run Isaac Sim. It teaches the layered nature of robotics:

- Geometry matters because the robot must know where things are.
- Kinematics matters because the robot must convert targets into joint commands.
- Physics matters because objects can slip, collide, fall, and bounce.
- Control matters because motion timing and drive gains affect stability.
- Software architecture matters because the task must be organized into states.
- Testing matters because autonomy must be verified, not assumed.
- Documentation matters because robotics systems are hard to understand without clear explanation.

## Final Documentation Checklist

A complete documentation package for this project should include:

- This manual.
- A short README with quick-start instructions.
- A diagram or screenshot of the scene.
- A list of required software versions.
- The final autonomous script path.
- The expected output files.
- Known limitations.
- How to reproduce a run.
- How to interpret pass/fail output.
- How the project evolved from Stage 1 to the final stage.

## Final Assessment

The final autonomous script is a coherent and standard simulation implementation for a beginner-to-intermediate robotics pick-and-place project.

Its strongest qualities are:

- It is staged from simple physics validation to full autonomy.
- It uses real simulation physics for grasping.
- It avoids hardcoded machine paths.
- It generates runtime planner files automatically.
- It reads the object pose from the live scene.
- It uses IK rather than one fixed replay pose.
- It verifies success and retries on failure.
- It logs useful data for debugging and documentation.

The main limitations are:

- Perception is simulator-state perception, not camera perception.
- The randomized workspace is intentionally narrow.
- The planner is task-specific.
- Real hardware deployment would require additional safety, calibration, sensing, and validation.

Within the scope of Isaac Sim robotic manipulation, this is a sound final autonomous robot implementation and is ready to document as the final stage of the project.
