The architecture has two layers:

- `final_autonomous_pick_place.py` is the Isaac Sim application and orchestrator.
- `ideal_robotic_system` contains reusable perception, planning, safety, control, sequencing, verification, and validation components.

## Overall execution flow

```text
Load stage
   ↓
Configure physics and reset robot
   ↓
Warm up RGB-D camera
   ↓
Detect cube and transform its pose
   ↓
Solve approach, grasp, lift and place poses
   ↓
Run collision and dynamic preflight checks
   ↓
Execute the pick-and-place state machine
   ↓
Verify grasp, lift and placement
   ↓
Success, bounded retry, or safe fault
```

## 1. Initialization and scene preparation

The controller starts in [`FinalAutonomousPickPlace`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/final_autonomous_pick_place.py:957).

It:

- Acquires the loaded Isaac Sim stage and timeline.
- Creates the rendered RGB-D camera.
- Loads experiment conditions such as cube color, mass and friction.
- Creates perception, planning, safety and supervision objects.
- Derives the live transform between the world and `/yumi`.
- Connects the controller to the right-arm joints and gripper drives.
- Selects or randomizes the initial cube position.

The scene reset occurs in [`reset_scene_for_next_play()`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/final_autonomous_pick_place.py:1036).

It:

- Resets PhysX.
- Recreates the cube and target markers.
- Moves the left arm out of the workspace.
- Places the right arm at its ready configuration.
- Opens the gripper.
- Clears previous faults, measurements and plans.

## 2. Readiness and camera warm-up

[`prepare()`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/final_autonomous_pick_place.py:1211) checks that:

- `/yumi` exists.
- The cube is within the validated pickup region.
- The controller and supervisor are ready.
- The timeline callback is registered.

After Play is pressed, the controller enters `camera_warmup`.

It waits for usable rendered RGB and depth frames. The arm is not allowed to move until the camera produces a valid observation.

## 3. RGB-D perception

[`plan_from_perception()`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/final_autonomous_pick_place.py:1083) requests an observation.

The perception pipeline performs:

1. RGB image acquisition.
2. Image-plane depth acquisition.
3. Chromatic cube segmentation using the configured cube color.
4. Nearest-depth-cluster filtering.
5. Pixel-to-3D back-projection.
6. Transformation into the YuMi base frame.
7. Confidence, timestamp, workspace and source validation.

The cube’s USD pose is not used for initial targeting. It is retained for simulation scoring and outcome verification.

## 4. Calibration and coordinate conversion

The camera estimate must be converted through:

```text
Image pixels → camera coordinates → world coordinates → YuMi base
```

`calibration.py` defines validated rigid transforms.

`isaac_perception.py` wraps the raw observation and applies the transform.

In this simulation, the world-to-YuMi relationship is derived from the live `/yumi` transform. A physical robot would still need measured hand–eye calibration.

## 5. Motion planning

The perceived cube position is converted into five TCP targets:

- Approach above the cube.
- Grasp pose.
- Lift pose.
- Position above the destination.
- Placement pose.

The controller attempts six-dimensional damped least-squares inverse kinematics for each target.

The IK solver considers:

- TCP position error.
- TCP orientation error.
- Joint limits.
- Damping near unstable configurations.
- Stable phase-specific seeds.
- Maximum deviation from known configurations.

If differential IK fails, the script records the failure and uses a bounded legacy pose planner as a fallback.

## 6. Planning preflight

Before movement, the entire plan must pass three checks.

### TCP collision preflight

`planning.py` checks:

- Workspace boundaries.
- Table clearance.
- Configured spherical obstacles.
- Sampled TCP trajectory points.

### Full-link collision preflight

`link_collision.py` approximates robot links using spheres and checks:

- Robot versus table.
- Robot versus obstacles.
- Nonadjacent self-collision.
- Clearance throughout the sampled trajectory.

### Dynamic preflight

`dynamics.py` estimates:

- Joint velocity.
- Joint acceleration.
- Joint jerk.

A rejected preflight prevents motion.

## 7. Task execution stages

The independent sequence generator is [`task_sequence.py`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/ideal_robotic_system/task_sequence.py:83).

It uses quintic minimum-jerk interpolation to avoid abrupt motion.

### Stage 1: `approach_above_cube`

The arm moves from its ready or recovery pose to a point above the perceived cube.

- Gripper remains open.
- Joint commands change smoothly.
- Runtime safety checks every command.

### Stage 2: `descend_to_cube`

The arm moves vertically toward the grasp pose.

- Cube remains stationary on the table.
- Gripper stays open.
- The fingers are positioned around the cube.

### Stage 3: `settle_open`

The arm holds its grasp pose briefly.

This allows:

- Arm motion to settle.
- Contact transients to decay.
- The gripper to start closing from a stable pose.

### Stage 4: `close_gripper`

Both gripper fingers close symmetrically.

The cube is not attached to the hand. PhysX determines whether contact and friction are sufficient.

The controller measures:

- Cube-to-finger-pad distance.
- Distance from the cube to each fingertip.
- Finger imbalance.
- Cube displacement.

### Stage 5: `lift`

Before lifting, [`replan_lift_from_post_close_cube()`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/final_autonomous_pick_place.py:1290) can update the lift trajectory using the cube’s actual post-contact position.

The arm then rises while the gripper remains closed.

A valid lift requires:

- Cube height above the table.
- Cube still near the finger pads.
- Acceptable finger symmetry.
- No evidence of slip or ejection.

### Stage 6: `transport`

The arm carries the cube toward the destination.

PhysX continues solving:

- Gravity.
- Contact forces.
- Friction.
- Inertia.
- Acceleration-induced loads.

The grasp must survive the trajectory; no carry assistance is used.

### Stage 7: `lower_to_place`

The arm descends toward the destination marker while maintaining the grasp.

The controller checks that the cube:

- Remains held.
- Approaches the target region.
- Does not collide improperly with the table.

### Stage 8: `place_hold`

The gripper maintains the cube at the placement pose briefly.

This provides a controlled transition from supported-by-gripper to supported-by-table.

### Stage 9: `release_open`

The fingers gradually open.

The cube should remain on the table because of physical contact with the surface, not because its pose is assigned programmatically.

### Stage 10: `retreat`

The arm moves upward from the placed cube.

The gripper first maintains the release opening and then returns to fully open.

This prevents the fingers from dragging or knocking the object.

### Stage 11: `final_settle`

The arm holds above the destination while the cube settles under PhysX.

The final placement error and gripper separation are then evaluated.

## 8. Runtime safety

Every generated command passes through `safety.py`.

`CommandSafetyGuard` checks:

- Arm joint limits.
- Gripper limits.
- Maximum joint change per update.
- Maximum gripper change per update.
- Finite numerical values.

`CellSafetyInterlock` models:

- Emergency-stop state.
- Guard state.
- Protective stop.
- Controller motors.
- Automatic operating mode.

These are simulation-level safety contracts, not safety-rated functions.

## 9. Control and PhysX

`control.py` defines simulator-independent command models.

`isaac_control.py` translates those commands into:

- Arm joint drive targets.
- Gripper drive targets.

The controller specifies desired actions. Isaac Sim and PhysX determine the resulting motion and contact behavior.

## 10. Verification and recovery

[`should_retry()`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/final_autonomous_pick_place.py:1346) evaluates phase-specific evidence.

Examples include:

- Gripper closed but cube not centered.
- Cube lost during lift.
- Excessive pad distance during transport.
- Placement outside tolerance.
- Cube still attached to the gripper after release.

If recovery is allowed:

1. The gripper opens.
2. The camera observes the scene again.
3. A new plan is produced.
4. Preflight checks run again.
5. A bounded new attempt starts.

Unsafe motion or exhausted attempts produce a fault instead of unlimited retries.

## 11. Completion

[`finish()`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/final_autonomous_pick_place.py:1506) records:

- Pass or failure.
- Failure reason.
- Attempts used.
- Perception observations.
- Planner mode and IK errors.
- Collision and dynamics reports.
- Safety events.
- Grasp measurements.
- Final cube location.
- Placement error.
- Supervisor state.

## Role of the `ideal_robotic_system` package

| Module | Responsibility |
|---|---|
| `task_sequence.py` | Pick-and-place phases and minimum-jerk trajectories |
| `camera_perception.py` | Generic RGB-D camera interface |
| `isaac_rgbd.py` | Isaac camera frames and chromatic cube detection |
| `perception.py` | Observation models and validity checks |
| `isaac_perception.py` | Isaac-specific and calibrated perception adapters |
| `calibration.py` | Rigid transforms between coordinate frames |
| `planning.py` | TCP workspace, obstacle and table preflight |
| `link_collision.py` | Full-link and self-collision approximation |
| `dynamics.py` | Velocity, acceleration and jerk validation |
| `control.py` | Simulator-independent robot commands |
| `isaac_control.py` | Isaac/PhysX joint-drive implementation |
| `safety.py` | Command guard and simulated cell interlocks |
| `supervisor.py` | Lifecycle, retry bounds and structured faults |
| `verification.py` | Simulator-independent lift verification |
| `experiment_config.py` | Payload, color and friction variations |
| `workspace_qualification.py` | Determines which workspace cells are qualified |
| `validate_consecutive.py` | Repeated-run acceptance campaign |
| `validate_grid.py` | Workspace-grid characterization |
| `validate_robustness.py` | Color, payload, friction and edge scenarios |
| `abb_control.py` | Non-transmitting ABB commissioning adapter |
| `baseline.py` | Reproducibility manifest and source hashes |
| `bridge_client.py` | Communication with the running Isaac Sim bridge |

In short, the top-level script answers “what happens now in Isaac Sim,” while `ideal_robotic_system` defines the reusable engineering rules governing how perception, planning, safety, control and verification should work.

---

The short answer is: your system already contains equivalents of most of these concepts, but you implemented them primarily in Python rather than through an Isaac Sim Action Graph.

The important distinction is between:

- How the system is wired together.
- How robot motion is calculated.
- How joint commands reach the simulated robot.
- How physics determines the outcome.

## The complete robotics stack

```text
Task goal
“Pick up this cube”
        ↓
Task supervisor / state machine
approach → grasp → lift → transport → release
        ↓
Perception and planning
RGB-D → cube pose → IK → safe trajectory
        ↓
Trajectory controller
smooth joint targets over time
        ↓
Articulation controller
joint position / velocity / effort commands
        ↓
Joint drives and actuators
stiffness, damping, force limits
        ↓
PhysX
motion, collision, friction, gravity and grasp outcome
```

Your project implements every layer in this diagram. It simply does not express them as an Action Graph.

## Direct comparison

| Isaac Sim term | Meaning | Equivalent in your project |
|---|---|---|
| Action Graph | Visual execution and data-flow graph | Python update callback and state-machine orchestration |
| Differential Controller | Converts mobile-robot velocity into wheel speeds | Not applicable to the YuMi arm |
| Differential IK Controller | Converts end-effector error into joint changes | Your damped least-squares IK solver |
| Articulation Controller | Applies position, velocity or effort commands to robot joints | `IsaacJointDriveController` |
| Articulation | The complete connected joint/link mechanism | The `/yumi` articulated robot |
| Joint drives | PhysX actuator model behind each joint | YuMi arm and gripper drive targets, stiffness, damping and force limits |
| Motion policy | Generates robot motion toward a target | Your IK, trajectory generator and preflight stack |
| Task controller | Decides which operation happens next | `PickPlaceSequence` and `TaskSupervisor` |
| Physics engine | Resolves the consequences of commands | PhysX |

# 1. What is an Action Graph?

An Action Graph is a visual programming system built on OmniGraph.

Instead of writing:

```python
if camera_ready:
    detect_cube()

if plan_valid:
    command_robot()
```

you connect visual nodes:

```text
Simulation Step
      ↓
Read Camera
      ↓
Detect Object
      ↓
Controller
      ↓
Articulation Controller
```

Action Graphs are therefore primarily an orchestration mechanism. They specify:

- When something runs.
- Which output feeds another component.
- Which robot receives the command.
- What happens every simulation frame.

The official Isaac Sim tutorial connects a simulation clock, a Differential Controller and an Articulation Controller inside an Action Graph. The graph is the wiring; the controller nodes contain the actual calculations. [Isaac Sim OmniGraph tutorial](https://docs.isaacsim.omniverse.nvidia.com/latest/omnigraph/omnigraph_tutorial.html)

### Your equivalent

Your equivalent is the callback registered in:

[`final_autonomous_pick_place.py`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/final_autonomous_pick_place.py:1389)

Conceptually:

```text
Isaac update event
      ↓
on_update()
      ↓
camera warm-up
      ↓
plan_from_perception()
      ↓
attempt_pose()
      ↓
safety checks
      ↓
robot_controller.apply()
      ↓
verification and recovery
```

So:

```text
Action Graph nodes and wires
             ≈
Your Python objects, method calls and update callback
```

They are two ways of expressing the same orchestration layer.

### Are you missing an Action Graph?

No.

An Action Graph is not required for a valid Isaac Sim robot system. Your Python architecture is more suitable for:

- Complex state machines.
- Unit testing.
- Structured errors.
- Validation campaigns.
- Bounded recovery.
- Reusable simulator-independent modules.
- Source control and code review.

Action Graphs are particularly useful for:

- ROS 2 publishing and subscribing.
- Sensor pipelines.
- Simple periodic control.
- Visual prototyping.
- Connecting clocks, cameras and controller nodes.
- Allowing non-programmers to inspect data flow.

A hybrid system is also possible: use an Action Graph for ROS 2 and sensor publication while keeping your autonomous controller in Python.

# 2. What is an articulation?

An articulation is a collection of rigid links connected by joints and solved as one mechanism.

For YuMi, it includes:

- Robot base.
- Left-arm links and joints.
- Right-arm links and joints.
- Gripper joints.
- Joint limits.
- Joint states.
- Joint drives.

In your USD stage, `/yumi` is the articulation.

An articulation is the robot’s physical mechanism. It is not a planning algorithm.

```text
YuMi articulation
├── base
├── left arm
│   ├── joint 1
│   ├── joint 2
│   └── ...
├── right arm
│   ├── joint 1
│   ├── joint 2
│   └── ...
└── grippers
    ├── finger joint 1
    └── finger joint 2
```

# 3. What is an Articulation Controller?

The Isaac Sim Articulation Controller is the low-level interface that sends commands to an articulation.

It accepts:

- Joint position targets.
- Joint velocity targets.
- Joint effort or torque commands.
- Joint names or indices.

The official documentation describes it as the low-level controller for joint position, velocity and effort. [Isaac Sim Articulation Controller](https://docs.isaacsim.omniverse.nvidia.com/latest/py/source/extensions/isaacsim.core.nodes/docs/ogn/OgnIsaacArticulationController.html)

It does not decide:

- Where the cube is.
- Which object to pick.
- Which trajectory is safe.
- Whether the grasp succeeded.
- When the gripper should close.

It only applies the requested joint commands.

### Your equivalent

Your equivalent is:

[`isaac_control.py`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/ideal_robotic_system/isaac_control.py)

Specifically:

```python
IsaacJointDriveController
```

Your controller receives:

```python
RobotCommand(
    arm=JointPositionCommand(...),
    gripper=GripperPositionCommand(...)
)
```

and writes those values into the YuMi joint-drive targets.

Therefore:

```text
Isaac Articulation Controller node
                 ≈
Your IsaacJointDriveController
```

They serve the same layer, although your adapter directly manages the USD/PhysX drive attributes rather than going through NVIDIA’s standard `ArticulationAction` wrapper.

That is a difference in API, not in architectural responsibility.

# 4. What is a Differential Controller?

This term is ambiguous because it can refer to two completely different things.

## Differential-drive controller

In many YouTube videos, “Differential Controller” means a controller for a two-wheeled mobile robot such as JetBot or Carter.

It converts:

```text
desired forward velocity
desired turning velocity
```

into:

```text
left wheel velocity
right wheel velocity
```

The calculation depends on wheel radius and distance between the wheels. [Isaac Sim mobile robot controllers](https://docs.isaacsim.omniverse.nvidia.com/latest/robot_simulation/mobile_robot_controllers.html)

For example:

```text
Input:  move forward at 1 m/s and rotate at 0.2 rad/s
                       ↓
Differential Controller
                       ↓
Output: left wheel = 9 rad/s, right wheel = 11 rad/s
```

This controller does not apply to your YuMi because YuMi is a fixed-base manipulator, not a differential-drive mobile robot.

## Differential inverse-kinematics controller

A differential IK controller is relevant to YuMi.

It calculates small joint changes that reduce end-effector pose error:

```text
desired TCP pose − current TCP pose
                    ↓
robot Jacobian
                    ↓
joint-angle correction
```

Conceptually:

\[
\Delta q = J^{+}\Delta x
\]

where:

- \( \Delta x \) is the end-effector pose error.
- \(J\) is the robot Jacobian.
- \(J^{+}\) is its inverse or damped pseudoinverse.
- \(\Delta q\) is the required joint change.

### Your equivalent

Your code uses:

```python
solve_dls_tcp_pose(...)
```

DLS means damped least squares. It is a form of differential inverse kinematics.

It accounts for:

- Position error.
- Orientation error.
- Robot Jacobian.
- Joint limits.
- Step bounds.
- Damping near singular configurations.

Therefore:

```text
Isaac Lab DifferentialIKController
                    ≈
Your solve_dls_tcp_pose()
```

Isaac Lab exposes a formal `DifferentialIKController`; your project implements the same general control principle inside its planner. [Isaac Lab controller API](https://isaac-sim.github.io/IsaacLab/main/source/api/lab/isaaclab.controllers.html)

# 5. IK solver versus controller

These terms are often used loosely.

A one-shot IK solver answers:

> “What joint configuration reaches this pose?”

```text
target TCP pose → joint configuration
```

A differential IK controller repeatedly answers:

> “Given the current pose error, what small joint change should I make now?”

```text
current error → small joint correction → repeat
```

Your system uses iterative DLS calculations to produce phase target configurations. It then interpolates between those joint configurations using minimum-jerk trajectories.

So your implementation combines:

```text
Differential IK mathematics
             +
Target-pose planning
             +
Joint-space trajectory generation
```

It is not merely sending a target directly to the robot.

# 6. What is the trajectory controller?

Once IK produces these configurations:

```text
q_ready
q_approach
q_grasp
q_lift
q_place_above
q_place
```

the arm should not jump directly between them.

Your [`task_sequence.py`](C:/Users/okafo/OneDrive/Documents/projects/robotics/isaac_sim/yumi/initial_yumi/scripts/ideal_robotic_system/task_sequence.py:83) generates intermediate joint targets using a quintic minimum-jerk timing law.

```text
IK target configurations
           ↓
minimum-jerk interpolation
           ↓
new joint target each simulation update
```

This is your trajectory-generation layer.

The distinction is:

- IK determines where the joints should eventually be.
- Trajectory generation determines how they move there.
- Articulation control applies each target.
- PhysX determines the physical response.

# 7. Where do joint drives fit?

A joint position target is not itself a force.

Each PhysX joint drive has parameters such as:

- Target position.
- Target velocity.
- Stiffness.
- Damping.
- Maximum force.

Conceptually:

\[
\tau = K_p(q_{\text{target}}-q) - K_d\dot q
\]

where:

- \(\tau\) is the actuator torque produced by the joint drive.
- \(K_p\) is the proportional gain, or drive stiffness.
- \(q_{\text{target}}\) is the commanded target joint position.
- \(q\) is the current joint position.
- \(K_d\) is the derivative gain, or drive damping.
- \(\dot q\) is the current joint velocity.

The drive uses position error and velocity to produce force or torque.

Your chain is:

```text
Minimum-jerk target angle
          ↓
IsaacJointDriveController
          ↓
PhysX joint drive
          ↓
Joint torque and movement
```

This distinction is extremely important for grasping.

When your code says “close the gripper,” it only changes the finger targets. The joint drives create finger forces, and PhysX determines whether those forces produce a stable contact.

# 8. Where does PhysX fit?

PhysX is below every controller.

```text
Controller says:
“Move finger toward this position”
                 ↓
Joint drive calculates actuator force
                 ↓
PhysX resolves:
collision
contact forces
friction
gravity
inertia
slip
object movement
```

Neither an Action Graph nor an Articulation Controller automatically guarantees a grasp.

They only deliver commands.

The grasp succeeds because your system has:

- Valid finger colliders.
- Real cube mass and inertia.
- Bounded friction.
- Suitable contact offsets.
- Symmetric finger motion.
- Suitable force limits.
- Stable trajectories.

# 9. What are Lula, RMPflow and motion policies?

These are higher-level manipulator motion-generation systems.

## Lula IK

Lula provides forward and inverse kinematics using a robot description. It can generate an `ArticulationAction` that is then sent to the robot’s articulation controller. NVIDIA notes that IK alone only finds a configuration; it does not necessarily provide a good collision-free trajectory. [Lula Kinematics Solver](https://docs.isaacsim.omniverse.nvidia.com/latest/manipulators/manipulators_lula_kinematics.html)

Your project already creates a YuMi description and uses its own DLS IK workflow.

## RMPflow

RMPflow is a reactive motion policy that combines objectives such as:

- Reaching a target.
- Avoiding obstacles.
- Avoiding joint limits.
- Maintaining smooth movement.
- Resolving redundant robot configurations.

It continuously generates motion rather than solving only a few fixed phase targets. [Isaac Sim RMPflow overview](https://docs.isaacsim.omniverse.nvidia.com/latest/manipulators/concepts/rmpflow.html)

Your equivalent responsibilities are distributed across:

```text
DLS IK
+ minimum-jerk trajectories
+ TCP collision preflight
+ full-link collision preflight
+ dynamic-limit checks
```

But they are not exactly the same.

Your system is primarily:

```text
plan → validate → execute
```

RMPflow is more:

```text
observe continuously → react continuously → generate next action
```

RMPflow would be useful if you wanted moving obstacles or continuously changing end-effector targets. Current NVIDIA documentation marks the older Lula/RMPflow interfaces as deprecated for new development in favor of newer Robot Motion APIs, so replacing your validated controller solely to follow an older tutorial would not be sensible. [Isaac Sim robot simulation overview](https://docs.isaacsim.omniverse.nvidia.com/latest/robot_simulation/index.html)

# 10. Your system by abstraction layer

| Layer | Question answered | Your component |
|---|---|---|
| Task | What task are we performing? | `TaskSupervisor` |
| State machine | What phase comes next? | `PickPlaceSequence` |
| Perception | Where is the cube? | RGB-D estimator |
| Calibration | In which coordinate frame? | `RigidTransform` |
| IK | Which joint configuration reaches it? | DLS TCP solver |
| Preflight | Is the plan acceptable? | Collision and dynamic validators |
| Trajectory | How do joints move smoothly? | Minimum-jerk interpolation |
| Runtime guard | Is this individual command allowed? | `CommandSafetyGuard` |
| Robot adapter | How is the command sent to Isaac? | `IsaacJointDriveController` |
| Actuator | What force moves each joint? | PhysX joint drives |
| Physics | What actually happens? | PhysX |
| Verification | Did the task physically succeed? | Grip, lift and placement checks |
| Recovery | What happens after failure? | `TaskSupervisor` and re-observation |

# 11. Would an Action Graph improve your project?

Not automatically.

Rewriting the entire controller as a graph would probably make:

- Recovery logic harder to maintain.
- Validation harder to automate.
- State transitions less testable.
- Structured reporting more awkward.
- Version-control review more difficult.

A sensible hybrid design would be:

```text
Action Graph
├── simulation clock
├── camera publication
├── ROS 2 topics
├── joint-state publication
└── external trigger
          ↓
Python autonomy controller
├── perception
├── planning
├── state machine
├── safety
├── recovery
└── verification
          ↓
Articulation interface
          ↓
PhysX
```

# Bottom line

You are not missing the major Isaac Sim concepts.

- Your Python update loop is the functional equivalent of Action Graph orchestration.
- Your `IsaacJointDriveController` occupies the Articulation Controller layer.
- A wheeled-robot Differential Controller does not apply to YuMi.
- Your DLS TCP solver is conceptually equivalent to differential inverse kinematics.
- Your minimum-jerk sequence is the trajectory-generation layer.
- Your joint drives are the actuator layer.
- PhysX remains the physical authority.
- Your perception, safety, preflight, supervision and verification sit above the typical tutorial examples.

Most YouTube examples demonstrate one or two layers. Your project integrates nearly the entire manipulation stack.