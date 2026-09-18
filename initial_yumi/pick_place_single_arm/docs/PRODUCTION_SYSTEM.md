# YuMi single-active-arm production system

## Purpose and status

This application performs perception-driven cube pick-and-place in Isaac Sim. It selects one YuMi arm per cycle, keeps the other arm parked and collision-active, and places the cube at the shared target `(0.430, 0.030)` m in the YuMi base frame.

The measured pickup-region campaigns are complete:

| Arm | Qualified points | Tested failed boundary points | Uniform sampling spacing | Frontier remaining |
|---|---:|---:|---:|---:|
| Right | 942 | 172 | 20 mm | 0 |
| Left | 836 | 187 | 20 mm | 0 |

Random production positions are selected only from the eroded interior of the measured `qualified_cells`. Tested boundary failures are not sampled.

## Supported entry points

- `scripts/run_pick_place.py`: automatic launcher that selects the appropriate arm from the sampled cube position.

Arm-specific calibration and poses are supplied internally through a validated
`ArmProfile`; they are not separate controller copies or user-facing modes.

## Starting Isaac and the connector

Open the Stage 4 USD in Isaac Sim, open `scripts/isaac_connector.py` in the Script Editor, and run it. When Script Editor execution does not preserve the file location, set `YUMI_PICK_PLACE_ROOT` for that Isaac session as documented in the application README.

From a terminal at the repository root, submit automatic operation with:

```powershell
python initial_yumi\pick_place_single_arm\scripts\connector\client.py run_file --script scripts/run_pick_place.py
```

Use `--verbose` only when the complete connector and USD diagnostic response is needed.

## Runtime sequence

1. Validate repository-owned configuration and assets.
2. Choose a qualified interior cube position.
3. Select the eligible arm and park the inactive arm.
4. Reset the cube, placement marker, physics material, and RGB-D camera.
5. Acquire fresh rendered RGB-D frames and estimate the cube pose.
6. Validate observation frame, freshness, confidence, and workspace bounds.
7. Solve sequential multi-start Lula IK for approach, contact, lift, and placement poses.
8. Validate TCP workspace, trajectory dynamics, robot links, robot body, table, and parked-arm clearance.
9. Use cuMotion for collision-checked free-space segments and constrained interpolation for contact phases.
10. Physically close the gripper, verify a centered grasp, transport, release, verify placement, and return to park.
11. If execution verification fails, retarget the camera, wait for fresh frames, and retry within the configured attempt limit.

No kinematic cube attachment is used. Success is determined from physical cube and gripper geometry.

## Architecture

Host-compatible modules under `scripts/pick_place/` own configuration, arm profiles, workspace sampling, lifecycle state, reporting, verification, and dispatch. Isaac-specific adapters under `scripts/pick_place/isaac/` own scene construction, cameras, perception, Lula IK, cuMotion, collision checking, grasp measurement, recovery, task-plan composition, and controller orchestration.

Important modules include:

- `configuration.py`: validated portable configuration.
- `workspace.py`: measured-region loading, erosion, sampling, and dispatch.
- `runtime_state.py`: validated process-local state for Isaac's long-lived interpreter.
- `verification.py`: physical grasp, drop, placement, and retry classification.
- `isaac/perception.py`: construction and retargeting of RGB-D pipelines.
- `isaac/ik.py`: Lula asset generation, caching, and deterministic multi-start IK.
- `isaac/cumotion.py`: cuMotion resources and free-space planning.
- `isaac/collision.py`: TCP, dynamic, full-link, body, table, and parked-arm preflight.
- `isaac/controller.py`: shared task lifecycle and execution orchestration.
- `isaac/cumotion_controller.py`: cuMotion specialization of the shared controller.

Configuration and request data use Pydantic models. Production modules contain no function-local imports, allowing dependencies to remain explicit and reviewable.

## Configuration and portability

`config/yumi_pick_place_config.json` is the authoritative runtime configuration. Repository paths are application-relative; absolute paths and parent traversal are rejected. The preserved robot and Stage 4 assets remain under the sibling `initial_yumi/yumi` tree.

Transient connector commands, results, generated Lula/cuMotion descriptions, and diagnostics belong under `.runtime/`. They are not source data and may be regenerated.

## Workspace terminology

The maps are best described as **empirically qualified pickup task regions**. They are subsets of task space for which the complete perception, approach, physical grasp, transport, placement, and parking sequence was demonstrated under the validated configuration. They are not the robot's unrestricted geometric workspace.

## Safety scope

The software performs simulation/application-level checks and fails closed on invalid observations, unsafe commands, planning violations, and collisions. These checks are not safety-rated controls and do not replace a certified robot controller, PLC, guarding, or emergency-stop system.

## Validation baseline

The current refactored baseline compiles successfully, passes all 57 automated tests, and has completed explicit right- and left-arm Isaac UI regression cycles with both arms returning to their fixed park poses.
